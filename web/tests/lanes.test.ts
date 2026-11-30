// Unit tests for the lane editor's geometry and map checks. Run: npm test.
import assert from "node:assert/strict";
import { test } from "node:test";
import {
  CAR_BOX, MapIndex, distanceToPolyline, exampleShapes, nextShape, offsetPolyline, parseShapes, pointInPolygon,
  polygonArea, polylineLength, samplePolyline, segmentIntersection, serializeShapes, simplify, validateShapes,
  type Shape, type Vec2,
} from "../src/lib/lanes.ts";

const P = (x: number, y: number): Vec2 => ({ x, y });
const lane = (id: string, points: Vec2[], width = 3.5): Shape => ({ id, kind: "lane", name: `Lane ${id}`, points, width });
const area = (id: string, points: Vec2[]): Shape => ({ id, kind: "area", name: `Area ${id}`, points, width: 0 });
const square = (x: number, y: number, s: number) => [P(x, y), P(x + s, y), P(x + s, y + s), P(x, y + s)];
const codes = (shapes: Shape[], map: MapIndex | null = null) => validateShapes(shapes, map).map((i) => i.code).sort();

test("segments: crossing, touching, parallel and collinear cases", () => {
  const x = segmentIntersection(P(0, 0), P(2, 2), P(0, 2), P(2, 0), true)!;
  assert.ok(Math.abs(x.x - 1) < 1e-12 && Math.abs(x.y - 1) < 1e-12);
  // Touching at an end: not a proper crossing, but it does meet.
  assert.equal(segmentIntersection(P(0, 0), P(1, 0), P(1, 0), P(1, 1), true), null);
  assert.ok(segmentIntersection(P(0, 0), P(1, 0), P(1, 0), P(1, 1), false));
  // A T: one end on the other's middle.
  assert.equal(segmentIntersection(P(0, 0), P(2, 0), P(1, 0), P(1, 1), true), null);
  assert.ok(segmentIntersection(P(0, 0), P(2, 0), P(1, 0), P(1, 1), false));
  // Parallel apart, and collinear: overlapping vs disjoint.
  assert.equal(segmentIntersection(P(0, 0), P(1, 0), P(0, 1), P(1, 1), false), null);
  assert.deepEqual(segmentIntersection(P(0, 0), P(2, 0), P(1, 0), P(3, 0), false), P(1.5, 0));
  assert.equal(segmentIntersection(P(0, 0), P(1, 0), P(2, 0), P(3, 0), false), null);
  assert.equal(segmentIntersection(P(0, 0), P(2, 0), P(1, 0), P(3, 0), true), null);
  // Near-miss just past an end.
  assert.equal(segmentIntersection(P(0, 0), P(1, 0), P(1.001, -1), P(1.001, 1), false), null);
});

test("polygons and polylines: area, inside, distance, length, sampling", () => {
  assert.equal(polygonArea(square(0, 0, 2)), 4);
  assert.equal(polygonArea([...square(0, 0, 2)].reverse()), -4); // clockwise is negative
  assert.ok(pointInPolygon(P(1, 1), square(0, 0, 2)));
  assert.ok(!pointInPolygon(P(3, 1), square(0, 0, 2)));
  const notched = [P(0, 0), P(4, 0), P(4, 4), P(2, 0.5), P(0, 4)];
  assert.ok(!pointInPolygon(P(2, 2), notched), "inside the notch is outside");
  assert.ok(pointInPolygon(P(1, 1), notched), "below the notch is inside");
  assert.equal(distanceToPolyline(P(1, 3), [P(0, 0), P(2, 0)]), 3);
  assert.equal(distanceToPolyline(P(5, 0), [P(0, 0), P(2, 0)]), 3); // past the end: to the endpoint
  assert.equal(distanceToPolyline(P(-1, 1), square(0, 0, 2), true), 1);
  assert.equal(polylineLength([P(0, 0), P(3, 4), P(3, 5)]), 6);
  const s = samplePolyline([P(0, 0), P(1.2, 0), P(1.2, 1.3)], 0.5);
  assert.equal(s.length, 6); // 0, 0.5, 1, 1.5, 2 and 2.5 m along (2.5 m is the end)
  assert.ok(s.every((q, i) => i === 0 || Math.abs(Math.hypot(q.x - s[i - 1].x, q.y - s[i - 1].y)) <= 0.5 + 1e-9));
  assert.ok(Math.abs(s[3].x - 1.2) < 1e-12 && Math.abs(s[3].y - 0.3) < 1e-12);
});

test("simplify keeps corners and drops points on the line; offset moves sideways", () => {
  const line = [P(0, 0), P(1, 0.01), P(2, 0), P(2, 2)];
  assert.deepEqual(simplify(line, 0.05), [P(0, 0), P(2, 0), P(2, 2)]);
  assert.deepEqual(simplify(line, 0.001), line);
  const left = offsetPolyline([P(0, 0), P(10, 0)], 2);
  assert.deepEqual(left, [P(0, 2), P(10, 2)]);
  const right = offsetPolyline([P(0, 0), P(10, 0), P(10, 10)], -1);
  assert.deepEqual(right[0], P(0, -1));
  // The corner moves along the averaged normal: diagonally out.
  assert.ok(Math.abs(right[1].x - (10 + Math.SQRT1_2)) < 1e-12 && Math.abs(right[1].y + Math.SQRT1_2) < 1e-12);
});

test("good shapes pass: two lanes side by side, a connected pair, separate areas", () => {
  const shapes = [
    lane("a", [P(0, 0), P(30, 0)]),
    lane("b", [P(30, 3.5), P(0, 3.5)]),              // oncoming, exactly one lane width away
    lane("c", [P(30, 0), P(60, 0), P(80, 5)]),        // continues lane a: joined end to start
    area("d", square(10, -6, 3)),
    area("e", square(13, -6, 3)),                     // shares an edge with d: touching, not overlapping
  ];
  assert.deepEqual(validateShapes(shapes), []);
});

test("broken shapes: too few points, a point drawn twice, crossing itself, no area, doubling back", () => {
  assert.deepEqual(codes([lane("a", [P(0, 0)])]), ["too-few-points"]);
  assert.deepEqual(codes([area("a", [P(0, 0), P(1, 0)])]), ["too-few-points"]);
  assert.deepEqual(codes([lane("a", [P(0, 0), P(10, 0), P(10.01, 0), P(20, 0)])]), ["same-point"]);
  assert.deepEqual(codes([area("a", [...square(0, 0, 5), P(0.02, 0.01)])]), ["same-point"], "closing point on top of the first");
  const bowtie = area("a", [P(0, 0), P(4, 4), P(4, 0), P(0, 4)]);
  assert.deepEqual(codes([bowtie]), ["self-intersection"]);
  // A loop with gentle corners (5-10 m radius) whose last stretch crosses its first.
  assert.deepEqual(codes([lane("a", [P(0, 0), P(20, 0), P(20, 20), P(10, 20), P(10, -10)])]), ["self-intersection"]);
  assert.deepEqual(codes([area("a", [P(0, 0), P(10, 0), P(20, 0.01)])]), ["no-area"]);
  assert.deepEqual(codes([lane("a", [P(0, 0), P(20, 0), P(5, 1)])]), ["doubles-back"]);
});

test("lane width and turn radius warnings", () => {
  assert.deepEqual(codes([lane("a", [P(0, 0), P(20, 0)], 6)]), ["lane-width"]);
  assert.deepEqual(codes([lane("a", [P(0, 0), P(20, 0)], 2)]), ["lane-width"]);
  // 90 degrees with 4 m segments: reach 2 m / tan(45 deg) = 2 m radius: too tight.
  const tight = validateShapes([lane("a", [P(0, 0), P(4, 0), P(4, 4)])]);
  assert.equal(tight.length, 1);
  assert.equal(tight[0].code, "tight-turn");
  assert.match(tight[0].message, /radius 2\.0 m/);
  assert.deepEqual(tight[0].at, P(4, 0));
  // The same corner with 20 m segments: 10 m radius, fine.
  assert.deepEqual(codes([lane("a", [P(0, 0), P(20, 0), P(20, 20)])]), []);
  // A gentle bend drawn with many points: fine.
  const arc = Array.from({ length: 19 }, (_, i) => P(20 * Math.cos((i * Math.PI) / 36), 20 * Math.sin((i * Math.PI) / 36)));
  assert.deepEqual(codes([lane("a", arc)]), []);
});

test("overlaps: areas crossing or nested; lanes crossing, too close, or almost connected", () => {
  assert.deepEqual(codes([area("a", square(0, 0, 4)), area("b", square(2, 2, 4))]), ["areas-overlap"]);
  assert.deepEqual(codes([area("a", square(0, 0, 10)), area("b", square(3, 3, 2))]), ["areas-overlap"], "one inside the other");
  assert.deepEqual(codes([area("a", square(0, 0, 4)), area("b", square(5, 0, 4))]), []);

  const cross = validateShapes([lane("a", [P(0, 0), P(40, 0)]), lane("b", [P(20, -20), P(20, 20)])]);
  assert.deepEqual(cross.map((i) => i.code), ["lanes-cross"]);
  assert.equal(cross[0].severity, "warning");
  assert.deepEqual(cross[0].at, P(20, 0));

  const close = validateShapes([lane("a", [P(0, 0), P(40, 0)]), lane("b", [P(40, 2), P(0, 2)])]);
  assert.deepEqual(close.map((i) => i.code), ["lanes-overlap"]);
  assert.match(close[0].message, /2\.0 m apart, their widths need 3\.5 m/);
  // 3.3 m apart is within the 0.3 m slack of 3.5 m.
  assert.deepEqual(codes([lane("a", [P(0, 0), P(40, 0)]), lane("b", [P(40, 3.3), P(0, 3.3)])]), []);

  const gap = validateShapes([lane("a", [P(0, 0), P(30, 0)]), lane("b", [P(30.8, 0), P(60, 0)])]);
  assert.deepEqual(gap.map((i) => i.code), ["lane-gap"]);
  assert.match(gap[0].message, /0\.80 m gap/);
  // Joined exactly: a connection, not a gap and not an overlap (the join is cleared).
  assert.deepEqual(codes([lane("a", [P(0, 0), P(30, 0)]), lane("b", [P(30, 0), P(60, 2)])]), []);
  // A merge: two lanes ending on the same point are connected, so being close is by design.
  assert.deepEqual(codes([lane("a", [P(0, -3), P(30, 0)]), lane("b", [P(0, 3), P(30, 0)])]), []);
  // Far apart: neither a gap nor anything else.
  assert.deepEqual(codes([lane("a", [P(0, 0), P(30, 0)]), lane("b", [P(40, 0), P(60, 0)])]), []);
});

test("broken shapes are reported once and left out of the pairwise checks", () => {
  const bowtie = area("a", [P(0, 0), P(4, 4), P(4, 0), P(0, 4)]);
  assert.deepEqual(codes([bowtie, area("b", square(1, 1, 1))]), ["self-intersection"]);
  const issues = validateShapes([lane("a", [P(0, 0), P(30, 0)], 9), area("b", square(0, 0, 4)), area("c", square(2, 2, 4))]);
  assert.deepEqual(issues.map((i) => i.severity), ["error", "warning"], "errors sort first");
});

// A synthetic map: flat road at z = -1.73 (the sensor rides 1.73 m up) on a
// 0.5 m grid over x 0..60, y -6..6, plus whatever else the test adds.
function syntheticMap(extra: number[][] = [], xs = 60): Float32Array {
  const pts: number[] = [];
  for (let x = 0; x <= xs; x += 0.5) for (let y = -6; y <= 6; y += 0.5) pts.push(x, y, -1.73);
  for (const p of extra) pts.push(...p);
  return new Float32Array(pts);
}
const box = (x0: number, x1: number, y0: number, y1: number, z0: number, z1: number) => {
  const out: number[][] = [];
  for (let x = x0; x <= x1 + 1e-9; x += 0.5) for (let y = y0; y <= y1 + 1e-9; y += 0.5) for (let z = z0; z <= z1 + 1e-9; z += 0.5) out.push([x, y, z]);
  return out;
};

test("map index: road height and neighbors", () => {
  const map = new MapIndex(syntheticMap([[10, 0, 5]]));
  assert.ok(Math.abs(map.ground(10.2, 0.3)! + 1.73) < 1e-6, "the one high point does not lift the road");
  assert.ok(Math.abs(map.ground(63, 0)! + 1.73) < 1e-6, "just off the map: the nearest cell's road");
  assert.equal(map.ground(200, 200), null);
  let n = 0;
  map.near(10, 0, 0.5, () => n++);
  assert.equal(n, 6); // (10, 0) itself, its 4 grid neighbors at 0.5 m, and the high point
});

test("lanes against the map: something in the lane, outside the map, and the car's own swept space", () => {
  // A parked car (4.5 x 1.8 x 1.5 m) on the lane centered at y = 0, 20-24.5 m along.
  const car = box(20, 24.5, -1, 1, -1.73 + 0.5, -1.73 + 1.5);
  const map = new MapIndex(syntheticMap(car));
  const l = lane("a", [P(2, 0), P(58, 0)]);
  const found = validateShapes([l], map);
  assert.deepEqual(found.map((i) => i.code), ["lane-blocked"]);
  assert.ok(found[0].at.x > 19 && found[0].at.x < 26, "points at the car");
  // The same lane shifted 4 m sideways misses it.
  assert.deepEqual(codes([lane("a", [P(2, 4), P(58, 4)])], map), []);
  // A lane running off the end of the map.
  const off = validateShapes([lane("a", [P(40, -3), P(80, -3)])], map);
  assert.deepEqual(off.map((i) => i.code), ["lane-unmapped"]);
  assert.match(off[0].message, /about 17 m/); // 63 m onward is more than 3 m from the last road point at 60 m
  // If the recording car drove through that space, the "car" was moving traffic: cleared.
  const marked = map.clearSweptVolume([0, 5, 10, 15, 20, 25, 30].map((x) => ({ x, y: 0, z: 0, heading: 0 })));
  assert.equal(marked, car.length);
  assert.deepEqual(codes([l], map), []);
  // The swept box is the car's body, not the road: road points stay.
  assert.ok(CAR_BOX.low > 0);
  let road = 0;
  map.near(22, 0, 0.6, (i) => { if (!map.transient[i] && Math.abs(map.points[3 * i + 2] + 1.73) < 1e-6) road++; });
  assert.ok(road > 0);
});

test("files: what is written reads back; bad files say what is wrong", () => {
  const shapes = [lane("s1", [P(1.234, -5.678), P(10, 0)]), area("s2", square(0, 0, 3))];
  const back = parseShapes(serializeShapes("07", shapes));
  assert.equal(back.sequence, "07");
  assert.deepEqual(back.shapes[0].points[0], P(1.23, -5.68)); // to the centimeter
  assert.equal(back.shapes[1].kind, "area");
  assert.throws(() => parseShapes("nope"), /not JSON/);
  assert.throws(() => parseShapes("{}"), /not an Atlas lane map/);
  const bad = (shape: object) => JSON.stringify({ format: "atlas-lane-map", version: 1, shapes: [shape] });
  assert.throws(() => parseShapes(bad({ id: "a", kind: "road", points: [] })), /kind/);
  assert.throws(() => parseShapes(bad({ id: "a", kind: "lane", points: [{ x: 1, y: "2" }] })), /finite x and y/);
  assert.throws(() => parseShapes(bad({ kind: "lane", points: [] })), /unique id/);
});

test("new shapes get the next free name and id", () => {
  assert.deepEqual(nextShape([], "lane"), { id: "s1", name: "Lane 1" });
  const shapes = [lane("s4", [P(0, 0), P(1, 0)]), { ...area("s2", []), name: "Area 7" }];
  shapes[0].name = "Lane 2";
  assert.deepEqual(nextShape(shapes, "lane"), { id: "s5", name: "Lane 3" });
  assert.deepEqual(nextShape(shapes, "area"), { id: "s5", name: "Area 8" });
});

test("the example has its three planted mistakes", () => {
  const path = Array.from({ length: 400 }, (_, i) => P(i * 0.5, 0)); // 200 m straight
  const found = codes(exampleShapes(path, 10));
  for (const c of ["areas-overlap", "lane-gap", "lanes-overlap"]) assert.ok(found.includes(c), `${c} in ${found}`);
  assert.ok(!found.some((c) => ["self-intersection", "too-few-points", "same-point", "doubles-back"].includes(c)), found.join());
});
