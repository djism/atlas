// Lane and area annotations drawn on top of a recorded drive's LiDAR map, and
// the checks that flag broken or overlapping shapes. Pure (no DOM, no
// Three.js), unit-tested in tests/lanes.test.ts. See docs/lane-editor.md.
//
// Coordinates: meters, on the ground, in the Velodyne frame of the drive's
// first scan (x forward, y left at scan 0). Not GPS: this map has no global
// position, only Atlas's own estimated one.

export interface Vec2 { x: number; y: number }
export type ShapeKind = "lane" | "area";

/**
 * A lane is a centerline drawn in the direction of travel, with a width. An
 * area is a closed polygon (a crosswalk, a parking bay, a no-drive zone).
 */
export interface Shape {
  id: string;
  kind: ShapeKind;
  name: string;
  points: Vec2[];
  width: number; // meters, lanes only (0 for areas)
}

export type Severity = "error" | "warning";
export interface Issue {
  severity: Severity;
  code: string;
  message: string;
  shapes: string[]; // ids
  at: Vec2;         // where to look
}

/** Every threshold the checks use, in meters unless noted. */
export const LIMITS = {
  samePoint: 0.05,         // consecutive points closer than this are one point drawn twice
  minArea: 0.5,            // m^2
  minLaneWidth: 2.5,
  maxLaneWidth: 4.5,
  minTurnRadius: 4.0,      // tighter than a car can drive (a small car turns in about 5 m)
  doubleBackDeg: 120,      // a turn this sharp at one point is a fold, not a curve
  joined: 0.02,            // lane endpoints closer than this are connected
  almostJoined: 1.5,       // closer than this but not connected: probably meant to connect
  overlapSlack: 0.3,       // side-by-side lanes may overlap this much before it counts
  structureLow: 0.5,       // map points this far above the road...
  structureHigh: 2.0,      // ...up to this are something a car would hit
  structureWindow: 4,      // counted over any stretch of lane this long
  structurePoints: 40,     // this many in one stretch is something there, not noise
  laneMargin: 0.3,         // structure must be this far inside the lane's edge to count
  coverage: 3.0,           // a stretch with no map point this close is outside the map
  sample: 0.5,             // spacing of samples along a lane
} as const;

// ---------- geometry ----------

const sub = (a: Vec2, b: Vec2): Vec2 => ({ x: a.x - b.x, y: a.y - b.y });
const cross = (a: Vec2, b: Vec2) => a.x * b.y - a.y * b.x;
const dot = (a: Vec2, b: Vec2) => a.x * b.x + a.y * b.y;
export const dist = (a: Vec2, b: Vec2) => Math.hypot(a.x - b.x, a.y - b.y);
const lerp = (a: Vec2, b: Vec2, t: number): Vec2 => ({ x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t });

/**
 * Where segments ab and cd meet, or null. `proper`: only a crossing strictly
 * inside both (touching at an end, or running along each other, is not one).
 * Otherwise touching and collinear overlap count too.
 */
export function segmentIntersection(a: Vec2, b: Vec2, c: Vec2, d: Vec2, proper: boolean): Vec2 | null {
  const r = sub(b, a), s = sub(d, c), qp = sub(c, a);
  const denom = cross(r, s);
  const scale = Math.max(1e-12, Math.hypot(r.x, r.y) * Math.hypot(s.x, s.y));
  if (Math.abs(denom) <= 1e-12 * scale) {
    // Parallel. Collinear and overlapping counts only when touching counts.
    if (proper || Math.abs(cross(qp, r)) > 1e-9 * Math.max(1e-12, Math.hypot(r.x, r.y))) return null;
    const rr = dot(r, r);
    if (rr === 0) return dist(a, c) < 1e-9 ? a : null;
    const t0 = dot(qp, r) / rr, t1 = dot(sub(d, a), r) / rr;
    const lo = Math.max(0, Math.min(t0, t1)), hi = Math.min(1, Math.max(t0, t1));
    return lo <= hi + 1e-12 ? lerp(a, b, (lo + hi) / 2) : null;
  }
  const t = cross(qp, s) / denom, u = cross(qp, r) / denom;
  const e = 1e-9;
  const inside = proper ? t > e && t < 1 - e && u > e && u < 1 - e : t >= -e && t <= 1 + e && u >= -e && u <= 1 + e;
  return inside ? lerp(a, b, t) : null;
}

/** Signed area (counterclockwise positive), shoelace formula. */
export function polygonArea(p: Vec2[]): number {
  let s = 0;
  for (let i = 0; i < p.length; i++) s += cross(p[i], p[(i + 1) % p.length]);
  return s / 2;
}

/** Even-odd ray test. Points on the boundary may go either way. */
export function pointInPolygon(q: Vec2, p: Vec2[]): boolean {
  let inside = false;
  for (let i = 0, j = p.length - 1; i < p.length; j = i++) {
    const a = p[i], b = p[j];
    if (a.y > q.y !== b.y > q.y && q.x < ((b.x - a.x) * (q.y - a.y)) / (b.y - a.y) + a.x) inside = !inside;
  }
  return inside;
}

export function closestOnSegment(q: Vec2, a: Vec2, b: Vec2): Vec2 {
  const ab = sub(b, a), len2 = dot(ab, ab);
  if (len2 === 0) return a;
  return lerp(a, b, Math.min(1, Math.max(0, dot(sub(q, a), ab) / len2)));
}

export function distanceToPolyline(q: Vec2, p: Vec2[], closed = false): number {
  if (p.length === 1) return dist(q, p[0]);
  let best = Infinity;
  const n = closed ? p.length : p.length - 1;
  for (let i = 0; i < n; i++) best = Math.min(best, dist(q, closestOnSegment(q, p[i], p[(i + 1) % p.length])));
  return best;
}

export function polylineLength(p: Vec2[]): number {
  let s = 0;
  for (let i = 1; i < p.length; i++) s += dist(p[i - 1], p[i]);
  return s;
}

/** Points every `step` meters along a polyline, first and last included. */
export function samplePolyline(p: Vec2[], step: number): Vec2[] {
  if (p.length < 2) return p.slice();
  const out: Vec2[] = [p[0]];
  let carry = 0; // distance travelled since the last sample
  for (let i = 1; i < p.length; i++) {
    const len = dist(p[i - 1], p[i]);
    let at = step - carry;
    while (at <= len) {
      out.push(lerp(p[i - 1], p[i], at / len));
      at += step;
    }
    carry = len - (at - step);
  }
  if (dist(out[out.length - 1], p[p.length - 1]) > 1e-9) out.push(p[p.length - 1]);
  return out;
}

/** Douglas-Peucker: drop points that stay within `tolerance` of the simplified line. */
export function simplify(p: Vec2[], tolerance: number): Vec2[] {
  if (p.length < 3) return p.slice();
  const keep = new Uint8Array(p.length);
  keep[0] = keep[p.length - 1] = 1;
  const stack: [number, number][] = [[0, p.length - 1]];
  while (stack.length) {
    const [i, j] = stack.pop()!;
    let worst = -1, at = -1;
    for (let k = i + 1; k < j; k++) {
      const d = dist(p[k], closestOnSegment(p[k], p[i], p[j]));
      if (d > worst) { worst = d; at = k; }
    }
    if (worst > tolerance) {
      keep[at] = 1;
      stack.push([i, at], [at, j]);
    }
  }
  return p.filter((_, k) => keep[k]);
}

/**
 * The polyline moved sideways by `d` meters (positive = to the left of the
 * direction of travel). Each point moves along the average of its two
 * segments' normals: good for gentle curves, which is all lanes have.
 */
export function offsetPolyline(p: Vec2[], d: number): Vec2[] {
  if (p.length < 2) return p.slice();
  const normal = (a: Vec2, b: Vec2) => {
    const l = dist(a, b) || 1;
    return { x: -(b.y - a.y) / l, y: (b.x - a.x) / l };
  };
  return p.map((q, i) => {
    const n0 = i > 0 ? normal(p[i - 1], q) : null, n1 = i < p.length - 1 ? normal(q, p[i + 1]) : null;
    let n = n0 && n1 ? { x: n0.x + n1.x, y: n0.y + n1.y } : (n0 ?? n1)!;
    const l = Math.hypot(n.x, n.y);
    if (l < 1e-9) n = n1 ?? n0!;
    else n = { x: n.x / l, y: n.y / l };
    return { x: q.x + n.x * d, y: q.y + n.y * d };
  });
}

/** Turn at interior point i, in radians (0 = straight on). */
function turnAngle(p: Vec2[], i: number): number {
  const a = sub(p[i], p[i - 1]), b = sub(p[i + 1], p[i]);
  return Math.abs(Math.atan2(cross(a, b), dot(a, b)));
}

/** Edges as index pairs; an area's closing edge is included. */
function edges(s: Shape): [number, number][] {
  const n = s.points.length, out: [number, number][] = [];
  for (let i = 0; i + 1 < n; i++) out.push([i, i + 1]);
  if (s.kind === "area" && n >= 3) out.push([n - 1, 0]);
  return out;
}

// ---------- the LiDAR map, for checks against what the car saw ----------

/** The recording car's pose on the ground: sensor position (map frame) and heading (radians, +x = 0, counterclockwise). */
export interface CarPose { x: number; y: number; z: number; heading: number }

/**
 * The space the recording car's body fills, around the sensor (meters):
 * behind and ahead of it, to each side, and the height band above the road.
 * KITTI's car is a VW Passat wagon (4.8 x 1.8 m) with the Velodyne 1.73 m up
 * on a roof rack; the box is a little generous on width (mirrors).
 */
export interface CarBox { back: number; front: number; halfWidth: number; low: number; high: number; sensorHeight: number }
export const CAR_BOX: CarBox = { back: 1.5, front: 3.0, halfWidth: 1.0, low: 0.2, high: 2.0, sensorHeight: 1.73 };

/** Car poses from row-major 3x4 [R | t] matrices (the replay's atlasPose). */
export const carPoses = (poses: number[][]): CarPose[] =>
  poses.map((p) => ({ x: p[3], y: p[7], z: p[11], heading: Math.atan2(p[4], p[0]) }));

/**
 * Map points bucketed into square cells on the ground, for "what is near
 * here" questions. The road height at a place is a low percentile of the
 * heights in its cell: most returns near a road are the road itself, and the
 * lowest few can be noise below it.
 */
export class MapIndex {
  private readonly cells = new Map<number, number[]>();
  /** 1 for points known to be passing traffic, not structure (see clearSweptVolume). */
  readonly transient: Uint8Array;
  private readonly groundCache = new Map<number, number | null>();
  readonly points: Float32Array;
  readonly cell: number;

  constructor(points: Float32Array, cell = 2) {
    this.points = points;
    this.cell = cell;
    this.transient = new Uint8Array(points.length / 3);
    for (let i = 0; i < points.length / 3; i++) {
      const k = this.key(Math.floor(points[3 * i] / cell), Math.floor(points[3 * i + 1] / cell));
      const list = this.cells.get(k);
      if (list) list.push(i); else this.cells.set(k, [i]);
    }
  }

  private key(ix: number, iy: number) { return (ix + 50_000) * 100_000 + (iy + 50_000); }

  private cellGround(ix: number, iy: number): number | null {
    const k = this.key(ix, iy);
    if (this.groundCache.has(k)) return this.groundCache.get(k)!;
    const list = this.cells.get(k);
    let g: number | null = null;
    if (list && list.length >= 3) {
      const z = list.map((i) => this.points[3 * i + 2]).sort((a, b) => a - b);
      g = z[Math.floor(0.1 * (z.length - 1))];
    }
    this.groundCache.set(k, g);
    return g;
  }

  /** Road height near (x, y), searching outward up to 3 cells; null if there is no map there. */
  ground(x: number, y: number): number | null {
    const ix = Math.floor(x / this.cell), iy = Math.floor(y / this.cell);
    for (let r = 0; r <= 3; r++) {
      let best: number | null = null, bestD = Infinity;
      for (let dx = -r; dx <= r; dx++)
        for (let dy = -r; dy <= r; dy++) {
          if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue;
          const g = this.cellGround(ix + dx, iy + dy);
          if (g !== null && dx * dx + dy * dy < bestD) { best = g; bestD = dx * dx + dy * dy; }
        }
      if (best !== null) return best;
    }
    return null;
  }

  /**
   * Marks as transient every map point inside the box the car's own body
   * filled at some pose: that space was empty when the car drove through it,
   * so anything recorded there (usually the vehicle ahead, waiting at a light
   * or driving the same lane) was moving. This is the cheapest form of
   * free-space carving; points in space the car never drove through (parked
   * cars, oncoming traffic) are untouched. Returns how many were marked.
   */
  clearSweptVolume(poses: CarPose[], box: CarBox = CAR_BOX): number {
    let marked = 0;
    const reach = Math.hypot(Math.max(box.back, box.front), box.halfWidth);
    for (const p of poses) {
      const c = Math.cos(p.heading), s = Math.sin(p.heading), road = p.z - box.sensorHeight;
      this.near(p.x, p.y, reach, (i) => {
        const dx = this.points[3 * i] - p.x, dy = this.points[3 * i + 1] - p.y, up = this.points[3 * i + 2] - road;
        const fwd = c * dx + s * dy, left = -s * dx + c * dy;
        if (!this.transient[i] && fwd >= -box.back && fwd <= box.front && Math.abs(left) <= box.halfWidth && up >= box.low && up <= box.high) {
          this.transient[i] = 1;
          marked++;
        }
      });
    }
    return marked;
  }

  /** Calls visit(index) for every map point within `r` meters of (x, y) on the ground. */
  near(x: number, y: number, r: number, visit: (i: number) => void): void {
    const c = this.cell, r2 = r * r;
    for (let ix = Math.floor((x - r) / c); ix <= Math.floor((x + r) / c); ix++)
      for (let iy = Math.floor((y - r) / c); iy <= Math.floor((y + r) / c); iy++) {
        const list = this.cells.get(this.key(ix, iy));
        if (!list) continue;
        for (const i of list) {
          const dx = this.points[3 * i] - x, dy = this.points[3 * i + 1] - y;
          if (dx * dx + dy * dy <= r2) visit(i);
        }
      }
  }
}

// ---------- the checks ----------

const fmt = (v: number, digits = 1) => v.toFixed(digits);

/**
 * Every check on every shape and pair of shapes. Errors are shapes that are
 * broken or overlap; warnings are things a person should look at. Pass the
 * map to also check lanes against the LiDAR points. Pairwise checks compare
 * every segment pair: fine for the few hundred segments one person draws.
 */
export function validateShapes(shapes: Shape[], map: MapIndex | null = null): Issue[] {
  const out: Issue[] = [];
  const ok = new Set<string>(); // shapes well-formed enough for pairwise checks
  for (const s of shapes) if (checkShape(s, out)) ok.add(s.id);
  const good = shapes.filter((s) => ok.has(s.id));
  const lanes = good.filter((s) => s.kind === "lane"), areas = good.filter((s) => s.kind === "area");
  for (let i = 0; i < areas.length; i++)
    for (let j = i + 1; j < areas.length; j++) checkAreaPair(areas[i], areas[j], out);
  for (let i = 0; i < lanes.length; i++)
    for (let j = i + 1; j < lanes.length; j++) checkLanePair(lanes[i], lanes[j], out);
  if (map) for (const l of lanes) checkLaneAgainstMap(l, map, out);
  const rank = (i: Issue) => (i.severity === "error" ? 0 : 1);
  return out.sort((a, b) => rank(a) - rank(b));
}

/** Single-shape checks; returns whether the shape is sound enough to compare with others. */
function checkShape(s: Shape, out: Issue[]): boolean {
  const p = s.points, need = s.kind === "lane" ? 2 : 3;
  const issue = (severity: Severity, code: string, message: string, at: Vec2) =>
    out.push({ severity, code, message, shapes: [s.id], at });
  if (p.length < need) {
    issue("error", "too-few-points", `${s.name} has ${p.length} point${p.length === 1 ? "" : "s"}; ${s.kind === "lane" ? "a lane needs 2" : "an area needs 3"}`,
      p[0] ?? { x: 0, y: 0 });
    return false;
  }
  let sound = true;
  const n = p.length, closing = s.kind === "area";
  for (let i = 0; i < (closing ? n : n - 1); i++) {
    if (dist(p[i], p[(i + 1) % n]) < LIMITS.samePoint) {
      issue("error", "same-point", `${s.name} has two points on top of each other`, p[i]);
      sound = false;
      break;
    }
  }
  // Crossing itself: any two edges that are not neighbors meet.
  const es = edges(s);
  let crossings = 0, first: Vec2 | null = null;
  for (let i = 0; i < es.length; i++)
    for (let j = i + 1; j < es.length; j++) {
      const [a, b] = es[i], [c, d] = es[j];
      if (b === c || d === a) continue; // neighbors share a point
      const x = segmentIntersection(p[a], p[b], p[c], p[d], false);
      if (x) { crossings++; first ??= x; }
    }
  if (first) {
    issue("error", "self-intersection", `${s.name} crosses itself${crossings > 1 ? ` in ${crossings} places` : ""}`, first);
    sound = false;
  }
  if (s.kind === "area") {
    if (first) return sound; // a crossing outline's area is meaningless (a bowtie's cancels to zero)
    const area = Math.abs(polygonArea(p));
    if (area < LIMITS.minArea) {
      issue("error", "no-area", `${s.name} encloses almost no ground (${fmt(area, 2)} m²)`, p[0]);
      sound = false;
    }
    return sound;
  }
  // Lanes.
  if (s.width < LIMITS.minLaneWidth || s.width > LIMITS.maxLaneWidth)
    issue("warning", "lane-width", `${s.name} is ${fmt(s.width)} m wide; road lanes are ${fmt(LIMITS.minLaneWidth)} to ${fmt(LIMITS.maxLaneWidth)} m`, p[0]);
  let sharpest = 0, sharpestAt = 0, tightest = Infinity, tightestAt = 0;
  for (let i = 1; i + 1 < n; i++) {
    const theta = turnAngle(p, i);
    if (theta < 1e-3) continue;
    // The circle that leaves along both segments, touching them half the
    // shorter segment's length from the corner: radius = reach / tan(theta / 2).
    // A curve drawn with more, closer points gets a fairer (larger) estimate.
    const reach = Math.min(dist(p[i - 1], p[i]), dist(p[i], p[i + 1])) / 2;
    const radius = reach / Math.tan(theta / 2);
    if (theta > sharpest) { sharpest = theta; sharpestAt = i; }
    if (radius < tightest) { tightest = radius; tightestAt = i; }
  }
  const sharpestDeg = (sharpest * 180) / Math.PI;
  if (sharpestDeg > LIMITS.doubleBackDeg) {
    issue("error", "doubles-back", `${s.name} doubles back (a ${fmt(sharpestDeg, 0)}° turn at one point)`, p[sharpestAt]);
    sound = false;
  } else if (tightest < LIMITS.minTurnRadius) {
    issue("warning", "tight-turn", `${s.name} turns tighter than a car can (radius ${fmt(tightest)} m; a car needs about ${fmt(LIMITS.minTurnRadius, 0)} m)`, p[tightestAt]);
  }
  return sound;
}

function checkAreaPair(a: Shape, b: Shape, out: Issue[]): void {
  let at: Vec2 | null = null;
  for (const [i, j] of edges(a)) {
    for (const [k, l] of edges(b)) {
      at = segmentIntersection(a.points[i], a.points[j], b.points[k], b.points[l], true);
      if (at) break;
    }
    if (at) break;
  }
  // No edges cross: one may still lie wholly inside the other.
  const strictlyInside = (q: Vec2, poly: Shape) => pointInPolygon(q, poly.points) && distanceToPolyline(q, poly.points, true) > 1e-6;
  at ??= a.points.find((q) => strictlyInside(q, b)) ?? b.points.find((q) => strictlyInside(q, a)) ?? null;
  if (at) out.push({ severity: "error", code: "areas-overlap", message: `${a.name} and ${b.name} overlap`, shapes: [a.id, b.id], at });
}

function checkLanePair(a: Shape, b: Shape, out: Issue[]): void {
  const pa = a.points, pb = b.points;
  // Points where the two lanes are connected: an end of one on the other.
  const joins: Vec2[] = [];
  for (const e of [pa[0], pa[pa.length - 1]]) if (distanceToPolyline(e, pb) < LIMITS.joined) joins.push(e);
  for (const e of [pb[0], pb[pb.length - 1]]) if (distanceToPolyline(e, pa) < LIMITS.joined) joins.push(e);

  // 1. Crossing (strictly inside both segments).
  let crossing: Vec2 | null = null;
  for (let i = 0; i + 1 < pa.length && !crossing; i++)
    for (let k = 0; k + 1 < pb.length && !crossing; k++)
      crossing = segmentIntersection(pa[i], pa[i + 1], pb[k], pb[k + 1], true);
  if (crossing) {
    out.push({ severity: "warning", code: "lanes-cross", message: `${a.name} crosses ${b.name}: fine at an intersection, a mistake anywhere else`,
      shapes: [a.id, b.id], at: crossing });
    return; // a crossing pair always overlaps near the crossing; one report is enough
  }

  // 2. Almost connected: two ends close together but not joined.
  if (joins.length === 0) {
    let best = Infinity, at: Vec2 = pa[0];
    for (const e of [pa[0], pa[pa.length - 1]])
      for (const f of [pb[0], pb[pb.length - 1]]) {
        const d = dist(e, f);
        if (d < best) { best = d; at = lerp(e, f, 0.5); }
      }
    if (best >= LIMITS.joined && best <= LIMITS.almostJoined) {
      out.push({ severity: "error", code: "lane-gap", message: `${a.name} and ${b.name} almost connect (${fmt(best, 2)} m gap): snap the ends together`,
        shapes: [a.id, b.id], at });
      return;
    }
  }

  // 3. Side by side but too close: the lanes' strips overlap. Connected
  // lanes (one continues, merges into or splits from the other) are close
  // near the connection by design, so only unconnected lanes are compared.
  if (joins.length) return;
  const need = (a.width + b.width) / 2 - LIMITS.overlapSlack;
  let closest = Infinity, at: Vec2 | null = null;
  for (const q of samplePolyline(pa, 1)) {
    const d = distanceToPolyline(q, pb);
    if (d < need && d < closest) { closest = d; at = q; }
  }
  if (at)
    out.push({ severity: "error", code: "lanes-overlap",
      message: `${a.name} and ${b.name} overlap: centerlines ${fmt(closest)} m apart, their widths need ${fmt((a.width + b.width) / 2)} m`,
      shapes: [a.id, b.id], at });
}

function checkLaneAgainstMap(l: Shape, map: MapIndex, out: Issue[]): void {
  const samples = samplePolyline(l.points, LIMITS.sample);
  const r = Math.max(0.1, l.width / 2 - LIMITS.laneMargin);
  // Structure points near each sample (transient ones, the car's own swept space, left out).
  const near: number[][] = [];
  let uncovered = 0, uncoveredAt: Vec2 | null = null;
  for (const q of samples) {
    let covered = false;
    map.near(q.x, q.y, LIMITS.coverage, () => { covered = true; });
    const here: number[] = [];
    near.push(here);
    if (!covered) { uncovered++; uncoveredAt ??= q; continue; }
    const g = map.ground(q.x, q.y);
    if (g === null) continue;
    map.near(q.x, q.y, r, (i) => {
      const h = map.points[3 * i + 2] - g;
      if (!map.transient[i] && h >= LIMITS.structureLow && h <= LIMITS.structureHigh) here.push(i);
    });
  }
  // The densest stretch of `structureWindow` meters: distinct points in it.
  const span = Math.max(1, Math.round(LIMITS.structureWindow / LIMITS.sample));
  let most = 0, mostAt = l.points[0];
  for (let i = 0; i < samples.length; i++) {
    const seen = new Set<number>();
    for (let j = i; j < Math.min(samples.length, i + span); j++) for (const k of near[j]) seen.add(k);
    if (seen.size > most) { most = seen.size; mostAt = samples[Math.min(samples.length - 1, i + (span >> 1))]; }
  }
  if (most >= LIMITS.structurePoints)
    out.push({ severity: "warning", code: "lane-blocked",
      message: `${l.name} has something in it: ${most} map points ${fmt(LIMITS.structureLow)} to ${fmt(LIMITS.structureHigh)} m above the road within ${fmt(LIMITS.structureWindow, 0)} m. A parked car, traffic the map recorded, or a doubled map where drift built the street twice`,
      shapes: [l.id], at: mostAt });
  if (uncoveredAt) {
    const meters = Math.max(LIMITS.sample, (uncovered - 1) * LIMITS.sample);
    out.push({ severity: "warning", code: "lane-unmapped",
      message: `${l.name} leaves the mapped area: about ${fmt(meters, 0)} m with no LiDAR point within ${fmt(LIMITS.coverage, 0)} m`,
      shapes: [l.id], at: uncoveredAt });
  }
}

// ---------- files ----------

export const FILE_FORMAT = "atlas-lane-map";
const round = (v: number) => Math.round(v * 100) / 100;

/** A shareable JSON file of the shapes (coordinates to the centimeter). */
export function serializeShapes(sequence: string, shapes: Shape[]): string {
  return JSON.stringify({
    format: FILE_FORMAT,
    version: 1,
    sequence,
    frame: `KITTI sequence ${sequence}: meters on the ground, Velodyne frame of scan 0 (x forward, y left)`,
    shapes: shapes.map((s) => ({ ...s, width: round(s.width), points: s.points.map((p) => ({ x: round(p.x), y: round(p.y) })) })),
  }, null, 1);
}

/** Reads a file written by serializeShapes. Throws an Error saying what is wrong. */
export function parseShapes(text: string): { sequence: string; shapes: Shape[] } {
  let raw: unknown;
  try { raw = JSON.parse(text); } catch { throw new Error("the file is not JSON"); }
  const o = raw as Record<string, unknown>;
  if (!o || o.format !== FILE_FORMAT) throw new Error(`not an Atlas lane map (expected "format": "${FILE_FORMAT}")`);
  if (o.version !== 1) throw new Error(`unsupported version ${String(o.version)}`);
  if (!Array.isArray(o.shapes) || o.shapes.length > 1000) throw new Error("\"shapes\" must be a list of at most 1,000 shapes");
  const seen = new Set<string>();
  const shapes = o.shapes.map((s: Record<string, unknown>, i: number): Shape => {
    const where = `shape ${i + 1}`;
    if (!s || (s.kind !== "lane" && s.kind !== "area")) throw new Error(`${where}: kind must be "lane" or "area"`);
    if (typeof s.id !== "string" || !s.id || seen.has(s.id)) throw new Error(`${where}: needs a unique id`);
    seen.add(s.id);
    if (!Array.isArray(s.points) || s.points.length > 10_000) throw new Error(`${where}: points must be a list`);
    const points = s.points.map((p: Record<string, unknown>) => {
      if (!p || typeof p.x !== "number" || typeof p.y !== "number" || !Number.isFinite(p.x) || !Number.isFinite(p.y))
        throw new Error(`${where}: every point needs finite x and y`);
      return { x: p.x, y: p.y };
    });
    const width = typeof s.width === "number" && Number.isFinite(s.width) ? s.width : s.kind === "lane" ? 3.5 : 0;
    const name = typeof s.name === "string" && s.name.trim() ? s.name.trim().slice(0, 40) : `${s.kind === "lane" ? "Lane" : "Area"} ${i + 1}`;
    return { id: s.id, kind: s.kind, name, points, width };
  });
  return { sequence: typeof o.sequence === "string" ? o.sequence : "", shapes };
}

/** The next free "Lane n" / "Area n" name and a new id. */
export function nextShape(shapes: Shape[], kind: ShapeKind): { id: string; name: string } {
  const word = kind === "lane" ? "Lane" : "Area";
  let n = 1, id = 1;
  for (const s of shapes) {
    const m = new RegExp(`^${word} (\\d+)$`).exec(s.name);
    if (m) n = Math.max(n, Number(m[1]) + 1);
    const k = /^s(\d+)$/.exec(s.id);
    if (k) id = Math.max(id, Number(k[1]) + 1);
  }
  return { id: `s${id}`, name: `${word} ${n}` };
}

// ---------- the example ----------

/** The point `s` meters along a polyline (clamped to its ends). */
function pointAt(p: Vec2[], s: number): Vec2 {
  let acc = 0;
  for (let i = 1; i < p.length; i++) {
    const len = dist(p[i - 1], p[i]);
    if (acc + len >= s) return lerp(p[i - 1], p[i], len ? (s - acc) / len : 0);
    acc += len;
  }
  return p[p.length - 1];
}

/** The part of a polyline between `from` and `to` meters along it. */
export function slicePolyline(p: Vec2[], from: number, to: number): Vec2[] {
  const out: Vec2[] = [pointAt(p, from)];
  let acc = 0;
  for (let i = 1; i < p.length; i++) {
    acc += dist(p[i - 1], p[i]);
    if (acc > from && acc < to) out.push(p[i]);
  }
  out.push(pointAt(p, to));
  return out;
}

/**
 * An example map with three mistakes planted on purpose, so the checks have
 * something to find. Lane 1 follows the car's estimated path from `start`
 * meters for 60 m. Lane 2 is an oncoming lane drawn only 2.2 m beside it
 * (lanes 3.5 m wide: they overlap). Lane 3 carries on after Lane 1 but
 * starts 0.8 m past its end (a broken connection). Two crosswalks overlap.
 * Anything else the checks report comes from the map itself.
 */
export function exampleShapes(path: Vec2[], start: number): Shape[] {
  const drive = simplify(path, 0.1);
  const l1 = simplify(slicePolyline(drive, start, start + 60), 0.15);
  const l3 = simplify(slicePolyline(drive, start + 60.8, start + 110), 0.15);
  const l2 = offsetPolyline(l1, 2.2).reverse();
  // A crosswalk across both lanes 25 m in, and a second one drawn over it.
  const c = pointAt(l1, 25), ahead = pointAt(l1, 26);
  const fx = (ahead.x - c.x) / dist(c, ahead), fy = (ahead.y - c.y) / dist(c, ahead); // forward
  const box = (along: number, depth: number, fromSide: number, toSide: number) =>
    [[0, fromSide], [depth, fromSide], [depth, toSide], [0, toSide]].map(([f, side]) => ({
      x: c.x + fx * (along + f) - fy * side, y: c.y + fy * (along + f) + fx * side,
    }));
  return [
    { id: "s1", kind: "lane", name: "Lane 1", points: l1, width: 3.5 },
    { id: "s2", kind: "lane", name: "Lane 2", points: l2, width: 3.5 },
    { id: "s3", kind: "lane", name: "Lane 3", points: l3, width: 3.5 },
    { id: "s4", kind: "area", name: "Crosswalk", points: box(0, 3, -2, 4.5), width: 0 },
    { id: "s5", kind: "area", name: "Crosswalk copy", points: box(1.5, 3, -1, 5), width: 0 },
  ];
}
