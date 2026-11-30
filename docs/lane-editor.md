# Lane editor and map checks

The replay explorer (`/atlas/replay/`, **Edit lanes**) lets you draw lanes and
areas on top of Atlas's LiDAR map of a recorded KITTI drive, edit them, and see
a set of geometric and map-based checks re-run on every change. It is a small
road-map annotation tool: what a person drew is checked against itself, against
the other shapes, and against what the car's sensor actually recorded.

Try it: https://djism.github.io/atlas/replay/?seq=07&edit=1

## What you can do

- **Draw lane**: click points along a lane's centerline, in the direction of
  travel; Enter or a double-click finishes. A lane has a width (3.5 m by
  default, editable). Lane ends snap onto other lanes' ends, which is how two
  lanes become connected.
- **Draw area**: click corners; click the first corner or press Enter to close.
- **Select**: click a shape; drag its points; drag a faint midpoint to insert
  a point; drag the shape's body to move it; Delete removes a point or the
  shape. Undo/Redo (also Cmd/Ctrl+Z, Shift+Cmd/Ctrl+Z). Keys V, L, A pick tools.
- **Checks**: the panel lists every problem, errors first; clicking one
  centers the map on it. Shapes with problems are drawn red (error) or amber
  (warning); everything a person drew is otherwise ink, because blue is
  reserved on this site for what the sensor saw and what the car believed.
- **Files**: Export JSON / Import JSON (`"format": "atlas-lane-map"`, version
  1, coordinates to the centimeter). Shapes are also saved in this browser.
- **Example**: on first open, an example with three mistakes planted on
  purpose (an overlapping oncoming lane, a broken connection, two overlapping
  crosswalks). Anything else the checks report comes from the map.

Coordinates are meters on the ground in the frame of the drive's first scan
(x forward, y left), on Atlas's own map. That map is built from Atlas's
odometry, so it carries its drift (up to 2.1 m on sequence 07). It has no GPS
position.

## The checks (`web/src/lib/lanes.ts`)

All thresholds are in `LIMITS` at the top of the file.

| Check | Severity | How |
| --- | --- | --- |
| Too few points (lane < 2, area < 3) | error | count |
| A point drawn twice | error | consecutive points < 5 cm apart (an area's closing edge included) |
| Crosses itself | error | every pair of non-neighboring edges, segment intersection including touching and collinear overlap |
| Area with no ground | error | shoelace area < 0.5 m² (skipped for crossing outlines: a bowtie's signed area cancels) |
| Lane doubles back | error | a turn > 120° at one point |
| Areas overlap or nest | error | any proper edge crossing, else a vertex strictly inside the other polygon (shared edges are touching, not overlap) |
| Lanes overlap side by side | error | unconnected lanes whose centerlines come closer than the mean width minus 0.3 m, sampled every 1 m |
| Almost connected | error | unjoined lane ends within 2 cm to 1.5 m of each other |
| Lanes cross | warning | a proper crossing: fine at an intersection, a mistake anywhere else |
| Lane width | warning | outside 2.5 to 4.5 m |
| Too tight to drive | warning | radius of the circle tangent to both segments at half the shorter one: below 4 m |
| Something in the lane | warning | 40+ map points 0.5 to 2 m above the road within any 4 m of the lane (inside its edges minus 0.3 m) |
| Off the map | warning | lane samples with no map point within 3 m |

Pairwise checks compare every segment pair (quadratic). That is fine for the
tens of shapes one person draws; a real map would need a spatial index for
them too. Broken shapes are reported once and left out of the pairwise checks,
so one bad outline does not flood the list.

Connected lanes (an end of one on the other: a continuation, merge or split)
are close to each other by design, so the side-by-side overlap check skips
them. A first version cleared a fixed 8 m around each connection instead; a
test with two lanes merging at a shallow angle showed that was arbitrary.

### Checking lanes against the LiDAR map

The road height at a place is the 10th percentile of map heights in its
2 x 2 m cell (most returns near a road are the road; the lowest few can be
noise). "Something in the lane" counts points between 0.5 and 2 m above that,
in the densest 4 m stretch, because a parked car is a cluster, not a sprinkle.

Two things in the data had to be fixed before this check meant anything:

1. **The car's own body was in the map.** The first run flagged the lane the
   car had just driven with 400 to 1,400 points. About 2.6 % of every KITTI
   scan are returns 1.5 to 3 m from the sensor and 0.4 to 1.6 m above the
   road: the car's own roof and hood, which the replay export never removed,
   so every scan left a trail of car body along the driven lane.
   `atlas_kitti export-replay` now drops points nearer than `min_range=3` m
   (default); the replay data was regenerated (sequence 07: 373,319 -> 368,235
   map points; poses and every per-frame number unchanged). Points 0.5 to 1.5 m
   above the road within 1.2 m of the path, frames 400 to 700: about 600 ->
   about 30.
2. **Moving traffic is in the map.** A map built from every scan keeps the
   car ahead wherever it was seen (waiting at a light, or driving the same
   lane), and the recording car later drives through those ghosts. The editor
   clears them with the cheapest form of free-space carving: any map point
   inside the box the recording car's own body filled at some pose (1.5 m
   behind to 3 m ahead of the sensor, 1 m to each side, 0.2 to 2 m above the
   road) was in space that was empty when the car got there, so it was moving
   (`MapIndex.clearSweptVolume`, 5,523 points on sequence 07, 9,904 on 04).
   Peak points per 4 m on the driven lane, by start along the path, sequence
   07: up to 248-278 before, mostly 0-60 after.

Measured with lanes along the car's own estimated path (60 m each, every
30 m of the drive): on sequence 04 the driven lane peaks at 18-32 points per
4 m (edges of the vehicle ahead, wider than the carved box), well under 40.
On sequence 07 the driven lane stays clean except near 420-450 m and
600-690 m. The last stretch is where the loop returns to its start: Atlas's
odometry map has drifted there (0.8-2 m), so the first pass's parked cars land
inside the second pass's lane. The map contains a doubled street, which is
exactly what loop closure (docs/slam.md) fixes in the poses but this replay
map does not yet use. A lane drawn 3.5 m to the left of the path (the
oncoming side) usually reports 110-210 points: parked cars or oncoming
traffic, which carving by the car's own footprint cannot tell apart.

What the warning therefore means: look here. It does not claim a wall.

## Tests

- `web/tests/lanes.test.ts` (13 tests, `npm test`): segment intersection
  (crossing, touching, T, parallel, collinear, near miss), area and inside
  tests including a notched polygon, sampling and simplification, a valid
  layout that must pass with no issues, every error and warning on a minimal
  example, a synthetic map with a parked car (found; missed by a lane 4 m
  over; cleared when the car's path sweeps through it; road points kept),
  file round trip and rejection messages, and the example's planted mistakes.
- Mutation checks, each caught: ignoring the carving (1 failure), counting
  touching areas as overlapping (1), flipping the overlap slack's sign (2),
  comparing an area's closing edge with its neighbor (5).
- Browser (`web/e2e/smoke.spec.ts`, "lane editor"): the planted mistakes are
  listed; the broken connection is fixed by dragging Lane 3's first point near
  Lane 1's last (it snaps exactly; the issue disappears), undone and redone;
  a new lane and a self-crossing area are drawn and the crossing is flagged;
  shapes survive a reload; leaving the editor restores the cameras.
  `?trace=1` exposes map-to-page coordinates for the test.

## Limits

- Shapes are geometry plus a width. There is no lane graph stored
  (successors are only implied by snapped ends), no lane boundaries or their
  types, no speed limits, signals or rules, no 3D (heights come from the map).
- The map is Atlas's odometry map, with its drift. Building it from the
  loop-closed poses would remove the doubled street on sequence 07.
- Carving uses only the recording car's footprint. Proper free-space carving
  would trace each LiDAR ray and clear everything it passed through, which
  would also remove oncoming traffic.
- One person, one browser. No accounts, sharing, review or merge of edits.
- Checks run in TypeScript in the page (about 10 ms for the example on an M4,
  with the map check), not in the C++ engine.
