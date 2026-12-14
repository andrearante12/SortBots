# Camera mounts for the support robot

Brackets that put a camera on the support UGV's top plate — the second real
robot, `robot_1`, whose own stack lands separately. Two families, one rover
interface:

| | part | status |
|---|---|---|
| **D435** | `stl/d435_base.stl` + `stl/d435_cradle.stl` | this model, parametric, not yet printed |
| **IMX219** | `legacy_imx219/*.stl` | on the robot now; STL is the master, no source survives |

Both bolt to the **same two holes** in the rover plate, 43.17 mm apart, so only
one of them can be fitted at a time. The D435 bracket replaces the CSI one.

## Build

```bash
hardware/setup_cad.sh                 # once per machine (CAD venv, never ROS/conda)
make cam-cad                          # rebuild stl/ + build/, run every clearance check
make cam-preview                      # build/preview.png, three views, no CAD kernel
make cam-test                         # the same checks as pytest
make cam-open                         # build/d435_assembly.step in FreeCAD
```

`params.py` holds every number. `model.py` builds the solids. `build.py` exports
and then **sweeps the whole tilt range for interference and exits 1 if anything
touches**, so a bad edit to `params.py` cannot quietly cost a reprint.

## The D435 bracket

Two printed parts and a hinge:

- **`d435_base`** — 58 × 32 × 23 mm, ~9 g. Bolts flat to the rover plate. Two
  round hinge ears, 5 mm each, 8.4 mm apart.
- **`d435_cradle`** — 62 × 30 × 23 mm, ~6 g. The camera screws to its plate;
  an 8 mm tab drops between the ears.

Tilt runs **15° up to 40° down** and is held by a **clamp bolt in an arc slot**,
not by pivot friction. Tighten it and the two ear faces squeeze the tab, which
locks the angle positively. The IMX219 bracket holds its angle by friction on
one M3, which is marginal under a 72 g camera on a 90 mm body.

With the camera at 0°, the optical axis sits **42.5 mm above the rover plate** —
about the same as the CSI bracket's ~43 mm.

### What is measured and what is assumed

Measured, off the printed `legacy_imx219/imx219_base.stl` and the plate itself:
the 43.17 mm hole spacing, the 3.27 mm plate, its 2.42 mm holes.

**Assumed, from the D435 datasheet, not from calipers:** the camera's two M3
holes are 45 mm apart with a 1/4-20 tripod thread centred between them, and the
body is 90 × 25 × 25 mm.  Because of that the cradle's camera holes are **slots
running in x**, so any real spacing from about **41 to 49 mm** still bolts up.
Measure the camera and set `D435.screw_spacing` if you want round holes.

Neither assumption blocks a print (checked 2026-12-14). The fore-aft position of
those holes in the camera's 25 mm depth is the other thing nobody measured, so
the body was swept at ±10 mm from where it is drawn, over the whole tilt range:
overlap with the base stays at zero throughout. The only effect of being wrong
is up to 7.5 mm of camera hanging past the plate's rear edge, which costs
nothing. That is why the plate is 30 mm deep and has no registration lip — a lip
placed from a guessed offset would be the one feature that could stop the camera
seating.

### Print

PLA, 0.2 mm layers, 4 walls, 25% infill. No supports and no raft for either
part: the base prints foot-down, the cradle prints plate-down with the tab
standing up. Together ~15 g and about 1.5 h.

Holes are drawn 0.2–0.3 mm oversize because a printed hole comes out that much
under its drawn size — the mistake that cost the IMX219 plate a reprint
(`legacy_imx219/MEASURED.md`).

### Screws

| where | screw | note |
|---|---|---|
| Base → rover plate | 2 × M3 × 12, washer + nut under the plate | drill the plate's 2.42 mm holes out to 3.3–3.4 first |
| Hinge pivot | 1 × M3 × 25 + nut | hex pocket in the +x ear holds the nut; one hex key |
| Hinge clamp | 1 × M3 × 25, washers both sides + nylock | this is what locks the tilt — tighten it, not the pivot |
| Camera → cradle | 2 × M3 × 8 | 4 mm plate + ~4 mm into the camera |

Optionally a third fixing through the ⌀7 centre hole into the camera's 1/4-20
tripod thread.

### Frame

`z = 0` is the rover plate's top face, `+Y` is where the lens looks, `x = 0` is
the centre line. Both parts are modelled in the assembled position at 0° tilt,
so `model.base()` and `model.cradle()` can be booleaned against each other
directly — which is exactly what `model.tilt_clearance()` does.

Tilt is `+` for lens **down**.
