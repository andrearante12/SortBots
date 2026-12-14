"""Every tweakable number for the support robot's camera brackets, in mm / g.

Change a value here, run `make cam-cad`, reopen hardware/camera_mount/stl/*.

Two bracket families share one rover interface:

  D435   - Intel RealSense D435/D435i, 90 x 25 x 25 mm, 72 g. Two printed
           parts: d435_base (bolts to the rover plate, carries the hinge) and
           d435_cradle (the camera screws to it, tilts on the hinge).
  IMX219 - the CSI camera bracket already printed and on the robot. No source
           survives; legacy_imx219/ holds the printed STLs and MEASURED.md.
           The numbers in Rover below were re-measured off that base.stl, so
           the D435 base drops onto the same two rover holes.

Frame (both parts, as exported): z = 0 is the rover plate's top face, +Y is
forward (the direction the lens looks), x = 0 is the bracket centre line.
Tilt is measured at the hinge: +alpha = lens points DOWN.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class Rover:
    """The support robot's top plate. MEASURED from the printed IMX219 base.stl
    (holes at x = +-21.585, y = 0, dia 3.5, through a 5 mm foot) and from the
    plate itself: the two holes are 43.17 mm apart centre to centre and the
    plate is 3.27 mm thick with 2.42 mm holes.

    The plate's own holes are too small for M3 to pass: drill them to 3.3-3.4.
    Only ONE bracket can use this hole pair, so the D435 base replaces the
    IMX219 base rather than sitting beside it.
    """
    hole_spacing: float = 43.17
    hole_d: float = 3.5          # M3 clearance (3.3) + 0.2 for print shrink
    plate_t: float = 3.27
    plate_hole_d: float = 2.42   # as delivered, before drilling


@dataclass(frozen=True)
class D435:
    """Intel RealSense D435 mounting interface.

    ASSUMED, not measured: the datasheet interface is two M3 x 0.5 holes about
    4.5 mm deep on the bottom of the front plate, 45 mm apart, with a 1/4-20
    UNC tripod thread centred between them. The cradle's camera holes are
    therefore SLOTS running in x with +-slot_play of travel, so a spacing
    anywhere in 41-49 mm still bolts up. Measure the real camera and set
    screw_spacing if you want round holes instead.

    Where those holes sit in the camera's 25 mm depth is unmeasured too, which
    is why plate_d is 30 and the cradle has no registration lip: the body was
    swept +-10 mm fore-aft over the whole tilt range and never touches the base
    (2026-12-14), so a wrong guess costs some overhang and nothing else, while
    a lip drawn from the same guess could stop the camera seating at all.
    """
    screw_spacing: float = 45.0
    screw_d: float = 3.4         # M3 clearance through the cradle
    slot_play: float = 2.0       # +- adjustment in x, absorbs a wrong spacing
    tripod_clear_d: float = 7.0  # centre hole: clears a 1/4-20 screw as a 3rd fixing
    body_w: float = 90.0
    body_d: float = 25.0
    body_h: float = 25.0
    mass_g: float = 72.0
    lens_above_base: float = 12.5  # optical axis above the camera's bottom face


@dataclass(frozen=True)
class Hinge:
    """Pivot plus a clamping arc slot.

    The IMX219 bracket pivots on one M3 through a 4 mm tab and holds its angle
    by friction alone. That is marginal for a 72 g camera on a 90 mm body, so
    this hinge is wider (8 mm tab, 5 mm ears) and adds a second M3 running in
    an arc slot: tighten it and the two ear faces clamp the tab, which locks
    the angle positively instead of relying on the pivot bolt's friction.

    arc_r is deliberately small. The arc's top sets the ear height, and the ear
    must stay under the cradle plate (clearance checked live in
    model.tilt_clearance). 7 mm of lever against a 0.04 N.m camera moment is
    already ~100x more clamping than needed.
    """
    pivot_z: float = 12.0        # pivot axis above the rover plate
    bolt_d: float = 3.4          # M3 clearance, pivot and clamp
    tab_t: float = 8.0           # cradle tab thickness
    slot_gap: float = 0.4        # tab-to-ear running clearance, total
    ear_t: float = 5.0
    arc_r: float = 7.0           # clamp bolt radius about the pivot
    arc_w: float = 3.6           # arc slot width (bolt_d + 0.2 print shrink)
    tilt_down: float = 40.0      # +alpha end of travel, lens down
    tilt_up: float = 15.0        # -alpha end of travel, lens up
    nut_af: float = 5.7          # M3 nut across flats + clearance
    nut_pocket_depth: float = 2.5


@dataclass(frozen=True)
class Base:
    """The part that bolts to the rover plate."""
    foot_w: float = 58.0         # x, same as the IMX219 base
    foot_d: float = 32.0         # y
    foot_t: float = 6.0          # z
    foot_fillet: float = 2.0
    ear_back: float = -8.0       # ear outline in y, below the boss
    ear_front: float = 9.0
    # The ear is a round boss about the pivot, so it covers the arc slot with
    # an even wall and needs no fillets. Its top (pivot_z + ear_boss_r) is what
    # the cradle plate has to clear, so model.tilt_clearance re-checks it.
    ear_boss_r: float = 11.0


@dataclass(frozen=True)
class Cradle:
    """The part the camera screws to."""
    plate_w: float = 62.0        # x
    plate_d: float = 30.0        # y
    plate_t: float = 4.0         # z
    plate_fillet: float = 3.0
    pivot_to_plate: float = 14.0  # pivot axis to the plate's underside
    tab_half_d: float = 6.0      # tab outline in y, +-
    # Material radius around the pivot. The tab's round end sweeps to
    # pivot_z - tab_round_r at every angle, so this must stay under pivot_z
    # minus the foot thickness or the tab grinds on the foot at 0 deg.
    tab_round_r: float = 5.0


@dataclass(frozen=True)
class Print:
    """PLA on a 0.4 mm nozzle, 0.2 mm layers, 4 walls, 25% infill."""
    density_g_cm3: float = 1.24
    infill_factor: float = 0.55
    # A printed hole comes out 0.2-0.3 mm under its drawn size. Every hole here
    # is already drawn oversize by that much (2026-12-12: the IMX219 camera
    # holes were drawn 1.8, printed ~1.5, and no M2 screw would enter).
    hole_shrink: float = 0.25


@dataclass(frozen=True)
class Params:
    rover: Rover = Rover()
    cam: D435 = D435()
    hinge: Hinge = Hinge()
    base: Base = Base()
    cradle: Cradle = Cradle()
    pr: Print = Print()


DEFAULT = Params()
