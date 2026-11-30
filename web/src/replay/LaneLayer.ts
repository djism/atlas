import * as THREE from "three";
import { color } from "../field/palette";
import { offsetPolyline, samplePolyline, type Issue, type Severity, type Shape, type ShapeKind, type Vec2 } from "../lib/lanes";

/** Everything the lane layer draws, as plain data (the editor owns it). */
export interface LaneScene {
  shapes: Shape[];
  selected: string | null;
  vertex: number | null; // selected vertex of the selected shape
  draft: { kind: ShapeKind; points: Vec2[]; hover: Vec2 | null; width: number } | null;
  snap: Vec2 | null;     // an endpoint the next click will join
  issues: Issue[];
  focus: number | null;  // index into issues
  editing: boolean;
}

// Human-made annotations are ink; problems are the semantic red and amber.
// Blue stays reserved for what the sensor saw and what the car believed.
const BAD = 0xc0262d, WARN = 0xb25e00;
const severityColor = (s: Severity | undefined) => (s === "error" ? BAD : s === "warning" ? WARN : color.ink);

/**
 * Lanes, areas, the drawing in progress, edit handles and issue markers,
 * drawn on the ground in the drive's data frame (z up). Rebuilt on every
 * update: a person draws tens of shapes, not thousands. While editing, it
 * draws over the point cloud (no depth test) so tree tops cannot hide a lane.
 */
export class LaneLayer {
  readonly group = new THREE.Group();
  private ground: (x: number, y: number) => number = () => -1.73;

  setGround(ground: (x: number, y: number) => number): void {
    this.ground = ground;
  }

  update(scene: LaneScene): void {
    this.clear();
    const worst = new Map<string, Severity>();
    for (const i of scene.issues)
      for (const id of i.shapes) if (worst.get(id) !== "error") worst.set(id, i.severity);
    const z = (p: Vec2, lift = 0.08) => new THREE.Vector3(p.x, p.y, this.ground(p.x, p.y) + lift);
    const depth = !scene.editing;
    const mat = {
      fill: (c: number, opacity: number) =>
        new THREE.MeshBasicMaterial({ color: c, transparent: true, opacity, side: THREE.DoubleSide, depthWrite: false, depthTest: depth }),
      line: (c: number, opacity = 1) => new THREE.LineBasicMaterial({ color: c, transparent: opacity < 1, opacity, depthTest: depth }),
      points: (c: number, size: number, opacity = 1) =>
        new THREE.PointsMaterial({ color: c, size, sizeAttenuation: false, transparent: opacity < 1, opacity, depthTest: depth }),
    };
    const add = (o: THREE.Object3D, order: number) => {
      o.renderOrder = order;
      o.frustumCulled = false;
      this.group.add(o);
    };
    const line = (pts: Vec2[], m: THREE.Material, closed = false, order = 11) => {
      const g = new THREE.BufferGeometry().setFromPoints(pts.map((p) => z(p, 0.1)));
      const l = closed ? new THREE.LineLoop(g, m) : new THREE.Line(g, m);
      if (m instanceof THREE.LineDashedMaterial) l.computeLineDistances();
      add(l, order);
    };
    const points = (pts: Vec2[], m: THREE.PointsMaterial, order: number) => {
      if (!pts.length) return;
      add(new THREE.Points(new THREE.BufferGeometry().setFromPoints(pts.map((p) => z(p, 0.14))), m), order);
    };

    for (const s of scene.shapes) {
      const sel = s.id === scene.selected, state = worst.get(s.id), c = severityColor(state);
      if (s.kind === "lane" && s.points.length >= 2) {
        const left = offsetPolyline(s.points, s.width / 2), right = offsetPolyline(s.points, -s.width / 2);
        const pos: number[] = [], idx: number[] = [];
        left.forEach((l, i) => {
          const r = right[i];
          pos.push(...z(l).toArray(), ...z(r).toArray());
          if (i > 0) idx.push(2 * i - 2, 2 * i - 1, 2 * i, 2 * i - 1, 2 * i + 1, 2 * i);
        });
        const g = new THREE.BufferGeometry();
        g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
        g.setIndex(idx);
        add(new THREE.Mesh(g, mat.fill(state ? c : color.ink, sel ? 0.2 : state ? 0.14 : 0.1)), 10);
        line(left, mat.line(c, sel ? 1 : 0.6));
        line(right, mat.line(c, sel ? 1 : 0.6));
        line(s.points, new THREE.LineDashedMaterial({ color: c, dashSize: 1.2, gapSize: 1.2, transparent: true, opacity: 0.8, depthTest: depth }));
        // Direction of travel: a chevron every 8 m.
        const along = samplePolyline(s.points, 8);
        for (let i = 1; i < along.length; i++) {
          const a = along[i - 1], b = along[i], d = Math.hypot(b.x - a.x, b.y - a.y);
          if (d < 2) continue;
          const fx = (b.x - a.x) / d, fy = (b.y - a.y) / d, m = { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 };
          const tip = { x: m.x + fx * 0.6, y: m.y + fy * 0.6 };
          const wing = (side: number) => ({ x: m.x - fx * 0.5 - fy * 0.7 * side, y: m.y - fy * 0.5 + fx * 0.7 * side });
          line([wing(1), tip, wing(-1)], mat.line(c, 0.85));
        }
      } else if (s.kind === "area" && s.points.length >= 3) {
        const shape = new THREE.Shape(s.points.map((p) => new THREE.Vector2(p.x, p.y)));
        const g = new THREE.ShapeGeometry(shape);
        const h = s.points.reduce((sum, p) => sum + this.ground(p.x, p.y), 0) / s.points.length;
        g.translate(0, 0, h + 0.06);
        add(new THREE.Mesh(g, mat.fill(state ? c : color.ink, sel ? 0.2 : state ? 0.16 : 0.09)), 10);
        line(s.points, mat.line(c, sel ? 1 : 0.7), true);
      } else {
        line(s.points, mat.line(BAD), s.kind === "area");
      }
      // Handles. Every vertex is grabbable while editing; the selected shape's are larger, with midpoints to insert new ones.
      if (scene.editing) {
        if (sel) {
          points(s.points, mat.points(color.ink, 12), 13);
          points(s.points.filter((_, i) => i !== scene.vertex), mat.points(color.paper, 7), 14);
          const n = s.points.length, mids: Vec2[] = [];
          for (let i = 0; i < (s.kind === "area" ? n : n - 1); i++) {
            const a = s.points[i], b = s.points[(i + 1) % n];
            mids.push({ x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 });
          }
          points(mids, mat.points(color.ink, 7, 0.45), 13);
        } else {
          points(s.points, mat.points(c, 6, 0.8), 12);
        }
      }
    }

    const d = scene.draft;
    if (d && d.points.length) {
      const path = d.hover ? [...d.points, d.hover] : d.points;
      if (d.kind === "lane" && path.length >= 2) {
        line(offsetPolyline(path, d.width / 2), mat.line(color.ink, 0.35));
        line(offsetPolyline(path, -d.width / 2), mat.line(color.ink, 0.35));
      }
      line(path, mat.line(color.ink), false, 12);
      if (d.kind === "area" && d.hover && d.points.length >= 2) line([d.hover, d.points[0]], mat.line(color.ink, 0.35), false, 12);
      points(d.points, mat.points(color.ink, 10), 13);
      points(d.points, mat.points(color.paper, 5), 14);
    }

    if (scene.snap) {
      const ring = new THREE.Mesh(new THREE.RingGeometry(0.9, 1.25, 32), mat.fill(color.ink, 0.9));
      ring.position.copy(z(scene.snap, 0.16));
      add(ring, 15);
    }

    scene.issues.forEach((issue, i) => {
      const focused = i === scene.focus;
      const r = focused ? 2.4 : 1.5;
      const ring = new THREE.Mesh(new THREE.RingGeometry(r - (focused ? 0.45 : 0.3), r, 40), mat.fill(severityColor(issue.severity), focused ? 1 : 0.85));
      ring.position.copy(z(issue.at, 0.18));
      add(ring, 16);
    });
  }

  dispose(): void {
    this.clear();
  }

  private clear(): void {
    for (const o of [...this.group.children]) {
      this.group.remove(o);
      const m = o as THREE.Mesh;
      m.geometry?.dispose();
      (m.material as THREE.Material | undefined)?.dispose();
    }
  }
}
