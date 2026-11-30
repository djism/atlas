// Smoke tests: does the published site actually work in a browser? Each test
// loads the production build, waits for the C++ engine (WebAssembly, in a Web
// Worker) to produce results, and checks them against loose, meaningful bounds.
// They gate the GitHub Pages deploy. They are not accuracy experiments; those
// are the C++ tests and atlas_experiment.
import { expect, test, type Page } from "@playwright/test";

const errors: string[] = [];

test.beforeEach(async ({ page }) => {
  errors.length = 0;
  // SMOKE_CPU_SLOWDOWN=3 runs the page on a 3x slower CPU, to rehearse slow machines.
  const slowdown = Number(process.env.SMOKE_CPU_SLOWDOWN ?? 1);
  if (slowdown > 1) {
    const cdp = await page.context().newCDPSession(page);
    await cdp.send("Emulation.setCPUThrottlingRate", { rate: slowdown });
  }
  page.on("pageerror", (e) => errors.push(`page error: ${e.message}`));
  page.on("console", (m) => {
    if (m.type() === "error") errors.push(`console error: ${m.text()} (${m.location().url})`);
  });
});

test.afterEach(() => {
  expect(errors, "no errors in the browser console").toEqual([]);
});

// The lab panel's metric value by its label, e.g. "With map" -> "3.7 mm".
const metric = (page: Page, label: string) =>
  page.locator(".panel .metrics div").filter({ has: page.locator("dt", { hasText: label }) }).locator("dd");

// "3.7 mm" / "1.2 cm" / "2.31 m" -> meters; "–" (no value yet) -> NaN.
async function meters(page: Page, label: string): Promise<number> {
  const m = /^([\d.]+) (mm|cm|m)$/.exec((await metric(page, label).innerText()).trim());
  if (!m) return NaN;
  return Number(m[1]) * ({ mm: 0.001, cm: 0.01, m: 1 } as const)[m[2] as "mm" | "cm" | "m"];
}

async function percent(page: Page, label: string): Promise<number> {
  const m = /^(\d+)%$/.exec((await metric(page, label).innerText()).trim());
  return m ? Number(m[1]) : NaN;
}

const panelChip = (page: Page) => page.locator(".panel .chip");

// Readings of a lab metric every 0.5 s for `seconds`, once it has a value.
// Judging a spread of readings, not one, keeps a momentary dip or spike (e.g.
// the doorway) from deciding the test.
async function sample(page: Page, read: () => Promise<number>, seconds = 10): Promise<number[]> {
  await expect.poll(read, { message: "metric has a value", timeout: 30_000 }).not.toBeNaN();
  const values: number[] = [];
  for (let t = 0; t < seconds * 2; t++) {
    const v = await read();
    if (Number.isFinite(v)) values.push(v);
    await page.waitForTimeout(500);
  }
  return values;
}
const median = (v: number[]) => [...v].sort((a, b) => a - b)[Math.floor(v.length / 2)];

test("home: the hero robot drives on the live engine", async ({ page }) => {
  await page.goto("./");
  const chip = page.locator(".hero .f-ui.bl .chip");
  await expect(chip).toHaveText(/Driving to point/, { timeout: 30_000 });
  const pose = page.locator(".hero .f-ui.bl .pill");
  const before = await pose.innerText();
  await expect.poll(() => pose.innerText(), { message: "the robot's pose changes", timeout: 15_000 }).not.toBe(before);
});

test("match two scans: ICP converges near the answer key", async ({ page }) => {
  await page.goto("./?lab=match#lab");
  await expect(panelChip(page)).toHaveText("Converged", { timeout: 30_000 });
  expect(await meters(page, "Error")).toBeLessThan(0.01);
  // The pass chart has one bar per completed pass, as many as the Pass readout says.
  const passes = Number(/\/ (\d+)/.exec(await metric(page, "Pass").innerText())![1]);
  const chart = page.getByTestId("pass-chart");
  await expect(chart.locator("rect.lc-bar")).toHaveCount(passes);
  await expect(chart.locator("circle.lc-dot")).toHaveCount(passes + 1);
});

test("get it lost: the map localizer stays on track", async ({ page }) => {
  await page.goto("./?lab=lost#lab");
  await expect(page.locator(".legend")).toContainText(/The map \(\d{1},?\d{3} points\)/, { timeout: 30_000 });
  // Judge the C++ map localizer against the answer key while the robot drives.
  const errors = await sample(page, () => meters(page, "With map"));
  expect(Math.max(...errors), "worst map-localizer error over 10 s").toBeLessThan(0.05);
  const match = await sample(page, () => percent(page, "Map match"));
  expect(median(match), "median map match").toBeGreaterThanOrEqual(80);
  // After 20 s of readings, the history chart draws both estimators.
  const chart = page.getByTestId("lost-chart");
  await expect(chart.locator("polyline.lc-map")).not.toHaveCount(0);
  await expect(chart.locator("polyline.lc-nomap")).not.toHaveCount(0);
  expect(await chart.locator("rect.lc-match, rect.lc-lost").count()).toBeGreaterThan(20);
});

test("shared link: the map comes from the house as it was when mapped", async ({ page }) => {
  // The same moved furniture, twice: once with the map surveyed from the
  // original house (mapped=, empty), once surveyed from the moved house.
  const room = "sofa:3.00,2.00;table:9.00,3.00;bed:4.50,6.00;box:2.00,2.00;box:9.00,6.00";
  await page.goto(`./?lab=lost&room=${room}&mapped=#lab`);
  await expect(page.locator("#tab-lost")).toHaveAttribute("aria-selected", "true");
  const stale = median(await sample(page, () => percent(page, "Map match")));
  const address = decodeURIComponent(new URL(page.url()).search);

  await page.goto(`./?lab=lost&room=${room}#lab`);
  const fresh = median(await sample(page, () => percent(page, "Map match")));
  expect(stale, "map of the original house: median match").toBeLessThan(80);
  expect(fresh, "map of the moved house: median match").toBeGreaterThanOrEqual(80);
  // The address bar keeps the setup (normalized), so the link can be shared on.
  expect(address).toBe(`?lab=lost&room=bed:4.50,6.00;sofa:3.00,2.00;table:9.00,3.00;box:2.00,2.00;box:9.00,6.00&mapped=`);
});

test("rearrange the house: the planner plans and the robot drives", async ({ page }) => {
  await page.goto("./?lab=plan#lab");
  await expect(panelChip(page)).toHaveText(/Driving to point/, { timeout: 30_000 });
  expect(Number(await metric(page, "Plans made").innerText())).toBeGreaterThanOrEqual(1);
  await page.waitForTimeout(5_000);
  expect(await metric(page, "Bumps").innerText()).toBe("0");
});

test("phone width: no sideways scrolling", async ({ page }) => {
  await page.setViewportSize({ width: 390, height: 844 });
  await page.goto("./?lab=lost#lab");
  await expect(panelChip(page)).toBeVisible();
  expect(await page.evaluate(() => document.documentElement.scrollWidth <= window.innerWidth)).toBe(true);
  await page.goto("./replay/?seq=07&frame=476");
  await expect(page.getByTestId("frame-stamp")).toBeVisible({ timeout: 30_000 });
  expect(await page.evaluate(() => document.documentElement.scrollWidth <= window.innerWidth), "replay page").toBe(true);
});

test("real data: recorded KITTI results switch between drives", async ({ page }) => {
  await page.goto("./#results");
  const section = page.locator("#results");
  await expect(section.getByText("not running live in this page")).toBeVisible();
  await expect(page.getByTestId("rd-verdict")).toHaveText("Atlas ahead on this drive");
  await expect(section.locator(".rd-svg polyline")).toHaveCount(4);
  await expect(section.locator(".rd-pair")).toHaveCount(11); // 1,100 steps in stretches of 100
  await section.getByRole("button", { name: /Sequence 04/ }).click();
  await expect(page.getByTestId("rd-verdict")).toHaveText("KISS-ICP ahead on this drive");
  await expect(section.locator(".rd-pair")).toHaveCount(9);
  const kiss = section.getByRole("button", { name: "KISS-ICP", exact: true });
  await kiss.click();
  await expect(kiss).toHaveAttribute("aria-pressed", "false");
  await expect(section.locator(".rd-svg polyline.rd-kiss")).toHaveCSS("opacity", "0");
  // A bar pair opens that stretch of the drive in the replay explorer.
  await section.locator("a.rd-pair").nth(3).click();
  await expect(page).toHaveURL(/replay\/\?seq=04&frame=90/);
  await expect(page.getByTestId("frame-stamp")).toContainText("Frame 90 / 270", { timeout: 30_000 });
});

test("replay explorer: a recorded drive loads, scrubs, jumps, plays and switches drives", async ({ page }) => {
  await page.goto("./replay/?seq=07&frame=476");
  await expect(page.getByTestId("replay-label")).toContainText("REPLAY");
  await expect(page.getByTestId("frame-stamp")).toContainText("Frame 476 / 1100", { timeout: 30_000 });
  await expect(page.getByTestId("frame-title")).toHaveText("Left turn, 4.3 m/s");
  await expect(page.getByTestId("atlas-step")).toHaveText("6.8 cm"); // matches the recorded run
  await expect(page.locator(".rp-canvas canvas")).toBeVisible();
  await page.getByRole("button", { name: "Next scan" }).click();
  await expect(page.getByTestId("frame-stamp")).toContainText("Frame 477 /");
  await page.getByRole("button", { name: /749 · Most drift/ }).click();
  await expect(page.getByTestId("frame-stamp")).toContainText("Frame 749 /");
  await expect(page).toHaveURL(/seq=07&frame=749/);
  for (const camera of ["Top", "Free orbit", "Chase"]) await page.getByRole("button", { name: camera, exact: true }).click();
  await page.getByRole("button", { name: "Play" }).click();
  await page.waitForTimeout(1500);
  await page.getByRole("button", { name: "Pause" }).click();
  const after = Number(/Frame (\d+)/.exec(await page.getByTestId("frame-stamp").innerText())![1]);
  expect(after).toBeGreaterThan(749); // playback advanced
  await page.getByRole("button", { name: "Sequence 04" }).click();
  await expect(page.getByTestId("frame-stamp")).toContainText("Frame 0 / 270", { timeout: 30_000 });
});

test("exact replay: the same link gives the same run, even on a 3x slower CPU", async ({ page }) => {
  // 15 s of simulated time at a short sensor range (the no-map tracker drifts,
  // the robot bumps and replans: plenty of chances for timing to leak in).
  const SCANS = 150;
  const run = async () => {
    await page.goto("./?lab=lost&range=3&trace=1#lab");
    await page.waitForFunction((n) => ((window as unknown as { __atlasTrace?: unknown[] }).__atlasTrace?.length ?? 0) >= n,
      SCANS, { timeout: 150_000, polling: 250 });
    return page.evaluate((n) => (window as unknown as { __atlasTrace: unknown[] }).__atlasTrace.slice(0, n), SCANS);
  };
  const normal = await run();
  const cdp = await page.context().newCDPSession(page);
  await cdp.send("Emulation.setCPUThrottlingRate", { rate: 3 });
  const slow = await run();
  await cdp.send("Emulation.setCPUThrottlingRate", { rate: 1 });
  expect(slow).toEqual(normal); // every pose of every scan, bit for bit
});

test("lane editor: the example's planted mistakes are found, fixed by dragging, undone, and new shapes checked", async ({ page }) => {
  type P = { x: number; y: number };
  type Lanes = { pageXY: (p: P) => P; shapes: () => { name: string; points: P[] }[] };
  const at = (p: P) => page.evaluate((q) => (window as unknown as { __atlasLanes: Lanes }).__atlasLanes.pageXY(q), p);
  const shape = (name: string) => page.evaluate((n) => (window as unknown as { __atlasLanes: Lanes }).__atlasLanes.shapes().find((s) => s.name === n)!, name);
  const issue = (code: string) => page.locator(`.le-issue[data-code="${code}"]`);

  await page.goto("./replay/?seq=07&frame=300&edit=1&trace=1");
  await expect(page.getByTestId("le-summary")).toContainText("error", { timeout: 30_000 });
  for (const code of ["areas-overlap", "lanes-overlap", "lane-gap"]) await expect(issue(code).first()).toBeVisible();
  await expect(page.getByTestId("le-shapes").locator("li")).toHaveCount(5);
  await expect(page).toHaveURL(/edit=1/);

  // Fix the broken connection: zoom in on it, then drag Lane 3's first point onto Lane 1's last.
  await issue("lane-gap").click();
  const view = page.locator(".rp-canvas canvas");
  const box = (await view.boundingBox())!;
  await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
  for (let i = 0; i < 10; i++) { await page.mouse.wheel(0, -400); await page.waitForTimeout(100); }
  await page.waitForTimeout(500);
  const from = await at((await shape("Lane 3")).points[0]);
  const to = await at((await shape("Lane 1")).points.at(-1)!);
  expect(Math.hypot(from.x - to.x, from.y - to.y)).toBeGreaterThan(14); // far enough apart on screen to grab the right one
  await page.mouse.move(from.x, from.y);
  await page.mouse.down();
  await page.mouse.move(to.x + 3, to.y + 2, { steps: 8 }); // near is enough: the end snaps onto Lane 1's
  await page.mouse.up();
  await expect(issue("lane-gap")).toHaveCount(0);
  expect((await shape("Lane 3")).points[0]).toEqual((await shape("Lane 1")).points.at(-1));
  await page.getByRole("button", { name: "Undo" }).click();
  await expect(issue("lane-gap")).toHaveCount(1);
  await page.getByRole("button", { name: "Redo" }).click();
  await expect(issue("lane-gap")).toHaveCount(0);

  // Draw a new lane (three clicks, Enter) and an area that crosses itself.
  await page.getByRole("button", { name: "Draw lane" }).click();
  const x0 = box.x + box.width * 0.2, y0 = box.y + box.height * 0.75;
  for (const [dx, dy] of [[0, 0], [60, -10], [120, -10]]) await page.mouse.click(x0 + dx, y0 + dy);
  await page.keyboard.press("Enter");
  await expect(page.getByTestId("le-shapes").locator("li")).toHaveCount(6);
  await page.getByRole("button", { name: "Draw area" }).click();
  const x1 = box.x + box.width * 0.75, y1 = box.y + box.height * 0.55;
  for (const [dx, dy] of [[0, 0], [70, 70], [70, 0], [0, 70]]) await page.mouse.click(x1 + dx, y1 + dy);
  await page.keyboard.press("Enter");
  await expect(issue("self-intersection")).toHaveCount(1);
  await expect(page.getByTestId("le-shapes").locator("li")).toHaveCount(7);

  // Saved in this browser: still there after a reload. Leaving the editor brings the cameras back.
  await page.waitForTimeout(500);
  await page.reload();
  await expect(page.getByTestId("le-shapes").locator("li")).toHaveCount(7, { timeout: 30_000 });
  await page.getByRole("button", { name: "Done editing" }).click();
  await expect(page.getByRole("button", { name: "Chase", exact: true })).toBeVisible();
  await expect(page).not.toHaveURL(/edit=1/);
  expect(await page.evaluate(() => document.documentElement.scrollWidth <= window.innerWidth)).toBe(true);
});
