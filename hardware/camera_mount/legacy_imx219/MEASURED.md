# IMX219 bracket — as printed, measured off the STLs

The CSI camera bracket already on the support robot. It was built in a chat
session whose CAD source was never committed and is now gone, so these two
STLs **are** the master: there is no parametric model to re-cut them from.

Every number below was re-measured from the triangles of the files in this
folder on 2026-12-12 (hole centres from the cylinder walls, so they are the
drawn sizes, not the printed ones). They are recorded here because the D435
bracket has to bolt to the same two rover holes.

To change this part: re-model it in `../params.py` + `../model.py` first.
Editing an STL is not worth it.

## imx219_base.stl — bolts to the rover plate

| | mm |
|---|---|
| Footprint | 58 (x) × 30 (y) |
| Foot thickness | 5 |
| Rover holes | 2 × ⌀3.5, at x = ±21.585, y = 0 → **43.17 apart** |
| Corner fillets | R1.5 |
| Hinge ears | outer faces x = ±7.2, each 5.0 thick |
| Tab slot | 4.4 wide (x = ±2.2), floor at z = 6.2 |
| Pivot hole | ⌀3.3, axis along x, at y = 0, **z = 13** |
| Nut pocket | 5.7 across flats × 2.5 deep, outer face of the +x ear |
| Overall height | 19 |

## imx219_mount.stl — the camera screws to it, tilts on the hinge

Exported in its own frame: the pivot axis is the origin, the camera plate is
below it in −y.

| | mm |
|---|---|
| Plate | 31 (x) × 30 (y) × 3 thick |
| Camera holes | 4 × ⌀2.2 at x = ±10.755, y = −19.405 / −33.185 → **21.51 × 13.78** |
| Hole bosses | ⌀4.5 counterbores on the underside |
| Plate corner fillets | R1 |
| Hinge tab | 4.0 thick (x = ±2), ⌀3.3 pivot hole |
| Overall | 31 × 45 × 12 |

## History worth keeping

- The camera holes were first drawn at 1.8 mm, the nominal size for an M2
  screw to tap its own thread in plastic. They printed at roughly 1.5 and no
  screw would enter. Opened to **2.2** — the size in the file here. Every hole
  in the D435 bracket is drawn oversize for the same reason.
- The rover plate's own holes measure **2.42**, too small to pass M3. Drill
  them to 3.3–3.4 before fitting any bracket, or use self-tapping M3.
- The base went through three heights: 51 → 24 → **19** (this file), as the
  hinge was lowered from 45 → 18 → 13 mm above the plate. 19 is the floor for
  this shape: lower and the tab slot cuts into the foot.
- The matching mount was also shortened (plate 12 → 9 mm above the hinge) but
  that version was never printed. The mount in this folder is the 12 mm one,
  which is what is on the robot, and the base here fits it.
