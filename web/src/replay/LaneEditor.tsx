import { useCallback, useEffect, useMemo, useRef, useState, type ReactNode } from "react";
import {
  dist, distanceToPolyline, exampleShapes, LIMITS, nextShape, parseShapes, pointInPolygon, polygonArea, polylineLength,
  serializeShapes, validateShapes, type MapIndex, type Shape, type ShapeKind, type Vec2,
} from "../lib/lanes";
import type { ReplayFrames, Seq } from "../lib/replay";
import type { ReplayView } from "./ReplayView";

export type Tool = "select" | "lane" | "area";

// Where the example starts along each drive (meters): stretches where the
// car's own lane is clear in the map, so the planted mistakes stand out.
const EXAMPLE_START: Record<Seq, number> = { "07": 210, "04": 60 };
const storageKey = (seq: Seq) => `atlas.laneMap.v1.${seq}`;
const HANDLE_PX = 11; // how close a pointer must be to grab a point
const CLICK_PX = 6;   // more movement than this is a pan, not a click
const DEFAULT_WIDTH = 3.5;
const WIDTHS = [2.75, 3, 3.25, 3.5, 3.75, 4, 4.5];
const KEYS: Record<Tool, string> = { select: "V", lane: "L", area: "A" };

const fmt = (v: number, digits = 0) => v.toLocaleString("en-US", { minimumFractionDigits: digits, maximumFractionDigits: digits });
const minPoints = (kind: ShapeKind) => (kind === "lane" ? 2 : 3);

function loadSaved(seq: Seq): Shape[] | null {
  try {
    const text = window.localStorage.getItem(storageKey(seq));
    return text ? parseShapes(text).shapes : null;
  } catch {
    return null;
  }
}

function example(frames: ReplayFrames, seq: Seq): Shape[] {
  return exampleShapes(frames.atlasPose.map((p) => ({ x: p[3], y: p[7] })), EXAMPLE_START[seq]);
}

interface Drag { id: string; index: number; from: Vec2; original: Vec2[]; moved: boolean }

/**
 * The lane editor on the replay explorer: draw lanes (centerlines in the
 * direction of travel) and areas on Atlas's LiDAR map, edit them, and see
 * the checks in lib/lanes.ts re-run on every change. Returns the pieces the
 * page places: the tool bar (over the 3D view), a hint line, and the side panel.
 */
export function useLaneEditor(opts: {
  view: ReplayView | null; host: HTMLElement | null; seq: Seq; frames: ReplayFrames | null; map: MapIndex | null; active: boolean;
}): { toolbar: ReactNode; hint: string; panel: ReactNode } {
  const { view, host, seq, frames, map, active } = opts;
  const [shapes, setShapes] = useState<Shape[]>([]);
  const [selected, setSelected] = useState<string | null>(null);
  const [vertex, setVertex] = useState<number | null>(null);
  const [tool, setTool] = useState<Tool>("select");
  const [draft, setDraft] = useState<Vec2[] | null>(null);
  const [hover, setHover] = useState<Vec2 | null>(null);
  const [snap, setSnap] = useState<Vec2 | null>(null);
  const [focus, setFocus] = useState<number | null>(null);
  const [message, setMessage] = useState<string | null>(null);
  const [, setHistoryVersion] = useState(0);
  const past = useRef<Shape[][]>([]), future = useRef<Shape[][]>([]);
  const loaded = useRef<Seq | null>(null);
  const toFit = useRef<Shape[] | null>(null); // shapes to frame once the editing camera is up
  const [loadVersion, setLoadVersion] = useState(0);
  const fileInput = useRef<HTMLInputElement>(null);

  // Shapes for this drive: what this browser saved, else the example.
  useEffect(() => {
    if (!frames) return;
    const initial = loadSaved(seq) ?? example(frames, seq);
    setShapes(initial);
    toFit.current = initial;
    setLoadVersion((v) => v + 1);
    setSelected(null); setVertex(null); setDraft(null); setFocus(null); setMessage(null);
    past.current = []; future.current = [];
    setHistoryVersion((v) => v + 1);
    loaded.current = seq;
  }, [seq, frames]);

  // Save in this browser (a convenience: Export is the real copy).
  useEffect(() => {
    if (loaded.current !== seq) return;
    const t = setTimeout(() => {
      try { window.localStorage.setItem(storageKey(seq), serializeShapes(seq, shapes)); } catch { /* private mode: not saved */ }
    }, 300);
    return () => clearTimeout(t);
  }, [shapes, seq]);

  const issues = useMemo(() => validateShapes(shapes, map), [shapes, map]);

  // The editing camera: on while active, framing the shapes when it opens or a drive loads.
  useEffect(() => {
    if (!view) return;
    view.setEditing(active);
    if (!active) return;
    const fit = toFit.current ?? live.current.shapes;
    toFit.current = null;
    const pts = fit.flatMap((s) => s.points);
    if (!pts.length) return;
    const xs = pts.map((p) => p.x), ys = pts.map((p) => p.y);
    const [x0, x1, y0, y1] = [Math.min(...xs), Math.max(...xs), Math.min(...ys), Math.max(...ys)];
    view.centerOn({ x: (x0 + x1) / 2, y: (y0 + y1) / 2 }, Math.max(30, x1 - x0, y1 - y0));
  }, [active, view, loadVersion]);

  // ---- history ----
  const remember = useCallback((current: Shape[]) => {
    past.current.push(current);
    if (past.current.length > 200) past.current.shift();
    future.current = [];
    setHistoryVersion((v) => v + 1);
  }, []);
  const commit = useCallback((next: Shape[]) => {
    setShapes((current) => { remember(current); return next; });
    setFocus(null);
  }, [remember]);
  const undo = useCallback(() => {
    const prev = past.current.pop();
    if (!prev) return;
    setShapes((current) => { future.current.push(current); return prev; });
    setVertex(null); setFocus(null);
    setHistoryVersion((v) => v + 1);
  }, []);
  const redo = useCallback(() => {
    const next = future.current.pop();
    if (!next) return;
    setShapes((current) => { past.current.push(current); return next; });
    setVertex(null); setFocus(null);
    setHistoryVersion((v) => v + 1);
  }, []);

  // ---- the latest state, for the pointer and key listeners ----
  const live = useRef({ shapes, selected, vertex, tool, draft, snap });
  live.current = { shapes, selected, vertex, tool, draft, snap };

  const finishDraft = useCallback(() => {
    const { draft: d, tool: t, shapes: all } = live.current;
    setDraft(null); setHover(null); setSnap(null);
    if (!d || t === "select") return;
    if (d.length < minPoints(t)) return; // too short to keep: dropped
    const { id, name } = nextShape(all, t);
    commit([...all, { id, kind: t, name, points: d, width: t === "lane" ? DEFAULT_WIDTH : 0 }]);
    setSelected(id); setVertex(null);
  }, [commit]);

  const deleteShape = useCallback((id: string) => {
    commit(live.current.shapes.filter((s) => s.id !== id));
    if (live.current.selected === id) { setSelected(null); setVertex(null); }
  }, [commit]);

  const chooseTool = useCallback((t: Tool) => {
    if (live.current.draft) finishDraft();
    setTool(t);
    setHover(null); setSnap(null);
  }, [finishDraft]);

  // ---- pointer and keys ----
  useEffect(() => {
    if (!active || !view || !host) return;
    const canvas = host.querySelector("canvas");
    if (!canvas) return;
    const local = (e: PointerEvent) => {
      const r = canvas.getBoundingClientRect();
      return { x: e.clientX - r.left, y: e.clientY - r.top };
    };
    const px = (p: Vec2, q: { x: number; y: number }) => {
      const s = view.toScreen(p);
      return Math.hypot(s.x - q.x, s.y - q.y);
    };
    // A point to grab: the selected shape's points and midpoints first, then any shape's points.
    const handleAt = (q: { x: number; y: number }): { id: string; index: number; mid: boolean } | null => {
      const { shapes: all, selected: sel } = live.current;
      const s = all.find((x) => x.id === sel);
      if (s) {
        for (let i = 0; i < s.points.length; i++) if (px(s.points[i], q) <= HANDLE_PX) return { id: s.id, index: i, mid: false };
        const n = s.points.length;
        for (let i = 0; i < (s.kind === "area" ? n : n - 1); i++) {
          const a = s.points[i], b = s.points[(i + 1) % n];
          if (px({ x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 }, q) <= HANDLE_PX) return { id: s.id, index: i, mid: true };
        }
      }
      for (let k = all.length - 1; k >= 0; k--)
        for (let i = 0; i < all[k].points.length; i++) if (px(all[k].points[i], q) <= HANDLE_PX) return { id: all[k].id, index: i, mid: false };
      return null;
    };
    const bodyAt = (p: Vec2): string | null => {
      const all = live.current.shapes;
      for (let k = all.length - 1; k >= 0; k--) {
        const s = all[k];
        if (s.kind === "lane" && s.points.length >= 2 && distanceToPolyline(p, s.points) <= s.width / 2) return s.id;
        if (s.kind === "area" && s.points.length >= 3 && pointInPolygon(p, s.points)) return s.id;
      }
      return null;
    };
    // A lane end the pointer is near (to join lanes exactly), skipping one shape's own ends.
    const laneEndNear = (q: { x: number; y: number }, skip: string | null): Vec2 | null => {
      let best: Vec2 | null = null, bestPx = HANDLE_PX + 4;
      for (const s of live.current.shapes) {
        if (s.kind !== "lane" || s.id === skip || s.points.length < 2) continue;
        for (const e of [s.points[0], s.points[s.points.length - 1]]) {
          const d = px(e, q);
          if (d < bestPx) { bestPx = d; best = e; }
        }
      }
      return best;
    };

    let down: { x: number; y: number; t: number } | null = null;
    let drag: Drag | null = null;
    let lastClick: { x: number; y: number; t: number } | null = null;

    const onDown = (e: PointerEvent) => {
      if (e.button !== 0) return;
      const q = local(e), p = view.pick(e.clientX, e.clientY);
      down = { ...q, t: performance.now() };
      if (!p || live.current.tool !== "select") return;
      const h = handleAt(q);
      const all = live.current.shapes;
      if (h) {
        const s = all.find((x) => x.id === h.id)!;
        let points = s.points, index = h.index;
        if (h.mid) {
          index = h.index + 1;
          const a = s.points[h.index], b = s.points[(h.index + 1) % s.points.length];
          points = [...s.points.slice(0, index), { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 }, ...s.points.slice(index)];
        }
        remember(all);
        if (h.mid) setShapes(all.map((x) => (x.id === s.id ? { ...x, points } : x)));
        drag = { id: s.id, index, from: p, original: points, moved: h.mid };
        setSelected(s.id); setVertex(index); setFocus(null);
      } else {
        const id = bodyAt(p);
        if (!id) return; // empty ground: the camera pans
        const s = all.find((x) => x.id === id)!;
        remember(all);
        drag = { id, index: -1, from: p, original: s.points, moved: false };
        setSelected(id); setVertex(null); setFocus(null);
      }
      view.setPanEnabled(false);
      host.setPointerCapture(e.pointerId);
    };

    const onMove = (e: PointerEvent) => {
      const q = local(e), p = view.pick(e.clientX, e.clientY);
      if (!p) return;
      const { tool: t, draft: d, shapes: all } = live.current;
      if (drag) {
        const g = drag;
        const s = all.find((x) => x.id === g.id);
        if (!s) return;
        g.moved = true;
        let points: Vec2[];
        if (g.index < 0) {
          const dx = p.x - g.from.x, dy = p.y - g.from.y;
          points = g.original.map((v) => ({ x: v.x + dx, y: v.y + dy }));
        } else {
          const isEnd = s.kind === "lane" && (g.index === 0 || g.index === s.points.length - 1);
          const target = isEnd ? laneEndNear(q, s.id) : null;
          setSnap(target);
          points = s.points.map((v, i) => (i === g.index ? target ?? p : v));
        }
        setShapes(all.map((x) => (x.id === g.id ? { ...x, points } : x)));
        return;
      }
      if (t === "select") {
        host.style.cursor = handleAt(q) ? "move" : bodyAt(p) ? "pointer" : "grab";
        return;
      }
      host.style.cursor = "crosshair";
      const end = t === "lane" ? laneEndNear(q, null) : null;
      const closing = t === "area" && d && d.length >= 3 && px(d[0], q) <= HANDLE_PX ? d[0] : null;
      setSnap(end ?? closing);
      setHover(d ? end ?? closing ?? p : null);
    };

    const onUp = (e: PointerEvent) => {
      const q = local(e);
      if (drag) {
        const g = drag;
        drag = null;
        view.setPanEnabled(true);
        setSnap(null);
        if (!g.moved) { // a plain click on a shape: selection only, nothing changed
          past.current.pop();
          setHistoryVersion((v) => v + 1);
        }
        try { host.releasePointerCapture(e.pointerId); } catch { /* already released */ }
        down = null;
        return;
      }
      const start = down;
      down = null;
      if (!start || Math.hypot(q.x - start.x, q.y - start.y) > CLICK_PX || performance.now() - start.t > 700) return; // a pan
      const p = view.pick(e.clientX, e.clientY);
      if (!p) return;
      const { tool: t, draft: d } = live.current;
      if (t === "select") { setSelected(null); setVertex(null); return; }
      const now = performance.now();
      const double = lastClick && now - lastClick.t < 400 && Math.hypot(q.x - lastClick.x, q.y - lastClick.y) < 8;
      lastClick = { ...q, t: now };
      if (double && d && d.length >= minPoints(t)) { lastClick = null; finishDraft(); return; }
      if (t === "area" && d && d.length >= 3 && px(d[0], q) <= HANDLE_PX) { finishDraft(); return; }
      const point = t === "lane" ? laneEndNear(q, null) ?? p : p;
      if (d && d.length && dist(d[d.length - 1], point) < LIMITS.samePoint) return; // the same spot twice
      setDraft([...(d ?? []), point]);
      setSelected(null); setVertex(null);
    };

    const onLeave = () => { if (!drag) { setHover(null); setSnap(null); } };

    const onKey = (e: KeyboardEvent) => {
      const el = e.target as HTMLElement | null;
      if (el && (el.tagName === "INPUT" || el.tagName === "SELECT" || el.tagName === "TEXTAREA")) return;
      const { draft: d, selected: sel, vertex: v, shapes: all } = live.current;
      const mod = e.metaKey || e.ctrlKey;
      if (mod && e.key.toLowerCase() === "z") { e.preventDefault(); if (e.shiftKey) redo(); else undo(); return; }
      if (mod && e.key.toLowerCase() === "y") { e.preventDefault(); redo(); return; }
      if (mod || e.altKey) return;
      if (e.key === "Enter" && d) { if (el?.tagName === "BUTTON") return; e.preventDefault(); finishDraft(); return; }
      if (e.key === "Escape") { if (d) finishDraft(); else { setSelected(null); setVertex(null); } return; }
      if (e.key === "Backspace" || e.key === "Delete") {
        if (d) { e.preventDefault(); setDraft(d.length > 1 ? d.slice(0, -1) : null); return; }
        const s = all.find((x) => x.id === sel);
        if (!s) return;
        e.preventDefault();
        if (v !== null && s.points.length > minPoints(s.kind)) {
          commit(all.map((x) => (x.id === s.id ? { ...x, points: x.points.filter((_, i) => i !== v) } : x)));
          setVertex(null);
        } else deleteShape(s.id);
        return;
      }
      const k = e.key.toLowerCase();
      if (k === "v") chooseTool("select");
      else if (k === "l") chooseTool("lane");
      else if (k === "a") chooseTool("area");
    };

    host.addEventListener("pointerdown", onDown, true); // capture: before the camera controls see it
    host.addEventListener("pointermove", onMove);
    host.addEventListener("pointerup", onUp);
    host.addEventListener("pointerleave", onLeave);
    window.addEventListener("keydown", onKey);
    return () => {
      host.removeEventListener("pointerdown", onDown, true);
      host.removeEventListener("pointermove", onMove);
      host.removeEventListener("pointerup", onUp);
      host.removeEventListener("pointerleave", onLeave);
      window.removeEventListener("keydown", onKey);
      host.style.cursor = "";
      view.setPanEnabled(true);
    };
  }, [active, view, host, remember, commit, undo, redo, finishDraft, deleteShape, chooseTool]);

  // ?trace=1 (tests only): where a map point is on the page, and the current shapes.
  useEffect(() => {
    if (!view || !host || new URLSearchParams(window.location.search).get("trace") !== "1") return;
    const w = window as unknown as { __atlasLanes?: unknown };
    w.__atlasLanes = {
      pageXY: (p: Vec2) => {
        const r = host.getBoundingClientRect(), s = view.toScreen(p);
        return { x: r.left + s.x, y: r.top + s.y };
      },
      shapes: () => live.current.shapes,
    };
    return () => { delete w.__atlasLanes; };
  }, [view, host]);

  // Leaving the editor finishes any drawing in progress.
  useEffect(() => {
    if (!active && live.current.draft) finishDraft();
  }, [active, finishDraft]);

  // ---- drawing ----
  useEffect(() => {
    if (!view) return;
    const fallback = frames ? frames.atlasPose[0][11] - 1.73 : -1.73;
    view.setLanes({
      shapes: active ? shapes : [], selected: active ? selected : null, vertex, issues: active ? issues : [], focus, editing: active, snap: active ? snap : null,
      draft: active && draft && tool !== "select" ? { kind: tool, points: draft, hover, width: DEFAULT_WIDTH } : null,
    }, (x, y) => map?.ground(x, y) ?? fallback);
  }, [view, shapes, selected, vertex, issues, focus, active, snap, draft, tool, hover, map, frames]);

  // ---- panel actions ----
  const exportFile = () => {
    const blob = new Blob([serializeShapes(seq, shapes)], { type: "application/json" });
    const a = document.createElement("a");
    a.href = URL.createObjectURL(blob);
    a.download = `atlas-lanes-seq${seq}.json`;
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 1000);
    setMessage(`Exported ${shapes.length} shape${shapes.length === 1 ? "" : "s"} as atlas-lanes-seq${seq}.json.`);
  };
  const importFile = async (file: File) => {
    try {
      const { sequence, shapes: read } = parseShapes(await file.text());
      commit(read);
      setSelected(null); setVertex(null);
      setMessage(sequence && sequence !== seq
        ? `Imported ${read.length} shapes drawn on sequence ${sequence}; this is sequence ${seq}, so they may not line up.`
        : `Imported ${read.length} shape${read.length === 1 ? "" : "s"}.`);
    } catch (e) {
      setMessage(`Could not import ${file.name}: ${(e as Error).message}.`);
    }
  };
  const focusIssue = (k: number) => {
    const i = issues[k];
    setFocus(k);
    setSelected(i.shapes[0] ?? null); setVertex(null);
    view?.centerOn(i.at);
  };

  const errors = issues.filter((i) => i.severity === "error").length, warnings = issues.length - errors;
  const plural = (n: number, w: string) => `${n} ${w}${n === 1 ? "" : "s"}`;
  const summary = issues.length === 0 ? "No problems found" : [errors && plural(errors, "error"), warnings && plural(warnings, "warning")].filter(Boolean).join(", ");
  const sel = shapes.find((s) => s.id === selected) ?? null;

  const hint = tool === "lane"
    ? draft ? "Click to add points. Ends snap to other lanes. Enter or double-click finishes; Backspace removes the last point." : "Click to start a lane's centerline, drawn in the direction of travel."
    : tool === "area"
      ? draft ? "Click to add corners. Click the first corner or press Enter to close the area." : "Click to place the first corner of an area."
      : "Click a shape to select it, drag its points to move them, drag a faint midpoint to add one. Drag the map to pan, scroll to zoom.";

  const toolbar = (
    <div className="le-tools">
      <div className="seg" role="group" aria-label="Editing tool">
        {(["select", "lane", "area"] as const).map((t) => (
          <button key={t} type="button" aria-pressed={tool === t} onClick={() => chooseTool(t)} title={`Shortcut: ${KEYS[t]}`}>
            {t === "select" ? "Select" : t === "lane" ? "Draw lane" : "Draw area"}
          </button>
        ))}
      </div>
    </div>
  );

  const panel = (
    <aside className="rp-side le-panel" aria-label="Lane editor">
      <div className="rp-frame-head">
        <p className="eyebrow">Lane editor · checks run live in this page</p>
        <h1 data-testid="le-summary">{summary}</h1>
        <p className="le-hint-inline">{hint}</p>
      </div>

      <div className="rp-block">
        <p className="rp-label">Checks</p>
        {issues.length ? (
          <ul className="le-issues" data-testid="le-issues">
            {issues.map((i, k) => (
              <li key={`${i.code}-${i.shapes.join("-")}-${k}`}>
                <button type="button" className="le-issue" aria-pressed={focus === k} data-code={i.code} onClick={() => focusIssue(k)}>
                  <span className={`le-chip le-${i.severity}`}>{i.severity === "error" ? "Error" : "Warning"}</span>
                  <span className="le-msg">{i.message}</span>
                </button>
              </li>
            ))}
          </ul>
        ) : (
          <p className="le-empty">Every shape is well formed and clear of the others{map ? ", and every lane is clear in the LiDAR map" : ""}.</p>
        )}
      </div>

      <div className="rp-block rp-thin">
        <p className="rp-label">Shapes · {shapes.length}</p>
        {shapes.length ? (
          <ul className="le-shapes" data-testid="le-shapes">
            {shapes.map((s) => {
              const flagged = issues.find((i) => i.shapes.includes(s.id));
              return (
                <li key={s.id} className={s.id === selected ? "is-selected" : ""}>
                  <button type="button" className="le-shape" aria-pressed={s.id === selected}
                    onClick={() => { setSelected(s.id); setVertex(null); if (s.points[0]) view?.centerOn(s.points[Math.floor(s.points.length / 2)]); }}>
                    <span className={`le-dot ${flagged ? `le-${flagged.severity}` : ""}`} aria-hidden="true" />
                    <span className="le-name">{s.name}</span>
                    <span className="le-meta">
                      {s.kind === "lane" ? `Lane · ${fmt(polylineLength(s.points))} m · ${fmt(s.width, 2)} m wide` : `Area · ${fmt(Math.abs(polygonArea(s.points)), 1)} m²`}
                    </span>
                  </button>
                  <button type="button" className="le-x" aria-label={`Delete ${s.name}`} onClick={() => deleteShape(s.id)}>×</button>
                </li>
              );
            })}
          </ul>
        ) : (
          <p className="le-empty">No shapes yet. Choose Draw lane or Draw area above the map, or load the example.</p>
        )}
        {sel && sel.kind === "lane" && (
          <label className="le-width" htmlFor="le-width">
            <span>{sel.name} width</span>
            <select id="le-width" value={sel.width} onChange={(e) => commit(shapes.map((s) => (s.id === sel.id ? { ...s, width: Number(e.target.value) } : s)))}>
              {[...new Set([...WIDTHS, sel.width])].sort((a, b) => a - b).map((w) => <option key={w} value={w}>{fmt(w, 2)} m</option>)}
            </select>
          </label>
        )}
      </div>

      <div className="le-actions">
        <button type="button" onClick={undo} disabled={!past.current.length}>Undo</button>
        <button type="button" onClick={redo} disabled={!future.current.length}>Redo</button>
        <button type="button" onClick={() => { if (frames) { commit(example(frames, seq)); setSelected(null); setMessage("Loaded the example: three mistakes are planted in it."); } }}>Load example</button>
        <button type="button" onClick={() => { commit([]); setSelected(null); setMessage(null); }} disabled={!shapes.length}>Clear all</button>
        <button type="button" onClick={exportFile} disabled={!shapes.length}>Export JSON</button>
        <button type="button" onClick={() => fileInput.current?.click()}>Import JSON</button>
        <input ref={fileInput} id="le-import" type="file" accept="application/json,.json" hidden
          onChange={(e) => { const f = e.target.files?.[0]; if (f) void importFile(f); e.target.value = ""; }} />
      </div>
      {message && <p className="le-message" role="status">{message}</p>}

      <p className="rp-note">
        Coordinates are meters on the ground in the frame of the drive's first scan (x forward, y left), on Atlas's own map, so they
        carry its drift. This is not GPS. Shapes are saved in this browser only; Export makes a file.
      </p>
      <details className="le-details">
        <summary>What is checked</summary>
        <ul>
          <li><b>Broken shapes:</b> too few points, a point drawn twice, an outline or lane that crosses itself, an area with no ground, a lane that doubles back.</li>
          <li><b>Overlaps:</b> areas that overlap or nest, lanes that are not connected but whose strips overlap side by side, lanes that cross (fine at an intersection).</li>
          <li><b>Connections:</b> lane ends within {fmt(LIMITS.almostJoined, 1)} m of each other that are not joined. Ends snap together when drawn.</li>
          <li><b>Drivability:</b> lane width outside {fmt(LIMITS.minLaneWidth, 1)} to {fmt(LIMITS.maxLaneWidth, 1)} m, turns tighter than a {fmt(LIMITS.minTurnRadius, 0)} m radius.</li>
          <li><b>Against the LiDAR map:</b> {LIMITS.structurePoints}+ points {fmt(LIMITS.structureLow, 1)} to {fmt(LIMITS.structureHigh, 1)} m above the road within {LIMITS.structureWindow} m of a lane, and stretches with no map at all. Space the recording car itself drove through is cleared first: anything there was moving.</li>
        </ul>
      </details>
    </aside>
  );

  return { toolbar, hint, panel };
}

