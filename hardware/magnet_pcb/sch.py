"""Write magnet_driver.kicad_sch from design.py.

Every connected pin gets a short wire stub ending in a net label or a power
symbol (LINKS groups are drawn as wires instead), unconnected pins get a
no-connect flag. Run inside KiCad's python (build.sh does).
"""
import math
import uuid

import design
import kilib
from sexp import Q, dump, find, first

U = 2.54            # schematic grid unit, mm
STUB = 2.54         # wire stub length from a pin end to its label
NS = uuid.UUID("6a1d3c52-55a0-4f0e-9b7e-0c9d5e0a7b11")
ROOT = str(uuid.uuid5(NS, "root"))
PROJECT = "magnet_driver"


def uid(*key):
    # deterministic, so regenerating doesn't churn every line in git
    return Q(str(uuid.uuid5(NS, "/".join(map(str, key)))))


def r(v):
    return "%g" % round(v, 4)


def rot(x, y, deg):
    """Lib (y-up) offset -> screen (y-down) offset after a CCW symbol rotation."""
    sx, sy = x, -y
    t = math.radians(deg)
    c, s = round(math.cos(t)), round(math.sin(t))
    return sx * c + sy * s, -sx * s + sy * c


def pin_geom(sym, at):
    """{pin: (x, y, dx, dy, type)}: screen position and the OUTWARD unit vector."""
    x0, y0, deg = at[0] * U, at[1] * U, at[2]
    out = {}
    for num, (_n, px, py, ang, typ) in kilib.pins(sym).items():
        ox, oy = rot(px, py, deg)
        ix, iy = rot(math.cos(math.radians(ang)), math.sin(math.radians(ang)), deg)
        out[num] = (x0 + ox, y0 + oy, -round(ix), -round(iy), typ)
    return out


def effects(size=1.27, justify=None, hide=False, bold=False):
    font = ["font", ["size", r(size), r(size)]]
    if bold:
        font.append(["bold", "yes"])
    e = ["effects", font]
    if justify:
        e.append(["justify"] + justify.split())
    if hide:
        e.append(["hide", "yes"])
    return e


def prop(key, val, x, y, justify=None, hide=False, deg=0):
    # a field's angle is composed with the symbol's rotation, so a symbol turned
    # 90/270 needs its fields at 90 too to read horizontally
    ang = str(deg) if deg in (90, 270) else "0"
    return ["property", Q(key), Q(val), ["at", r(x), r(y), ang], effects(justify=justify, hide=hide)]


def wire(a, b):
    return ["wire", ["pts", ["xy", r(a[0]), r(a[1])], ["xy", r(b[0]), r(b[1])]],
            ["stroke", ["width", "0"], ["type", "default"]], ["uuid", uid("w", a, b)]]


def label(name, x, y, dx, dy):
    ang, just = {(1, 0): (0, "left bottom"), (-1, 0): (180, "right bottom"),
                 (0, -1): (90, "left bottom"), (0, 1): (270, "right bottom")}[(dx, dy)]
    return ["label", Q(name), ["at", r(x), r(y), str(ang)], ["fields_autoplaced", "yes"],
            effects(justify=just), ["uuid", uid("l", name, x, y)]]


class Sheet:
    def __init__(self):
        self.items, self.libs, self.npwr = [], {}, 0

    def lib(self, lib_id):
        if lib_id not in self.libs:
            sym = kilib.symbol(lib_id)
            for sub in find(sym, "symbol"):
                for p in find(sub, "pin"):
                    num = str(first(p, "number")[1])
                    if (lib_id, num) in design.PIN_TYPES:
                        p[1] = design.PIN_TYPES[(lib_id, num)]
            self.libs[lib_id] = sym
        return self.libs[lib_id]

    def place(self, lib_id, ref, value, fp, x, y, deg, fields=None, power=False):
        sym = self.lib(lib_id)
        node = ["symbol", ["lib_id", Q(lib_id)], ["at", r(x), r(y), str(deg)], ["unit", "1"],
                ["exclude_from_sim", "no"],
                ["in_bom", "no" if power else (first(sym, "in_bom") or [0, "yes"])[1]],
                ["on_board", (first(sym, "on_board") or [0, "yes"])[1]], ["dnp", "no"], ["uuid", uid("sym", ref)]]
        for key in ("Reference", "Value"):
            if fields and key in fields:
                fx, fy, just = fields[key]
            else:
                lp = first([p for p in find(sym, "property") if p[1] == key][0], "at")
                ox, oy = rot(float(lp[1]), float(lp[2]), deg)
                fx, fy, just = x + ox, y + oy, None
            hide = power and key == "Reference"
            node.append(prop(key, ref if key == "Reference" else value, fx, fy, just, hide, deg))
        node.append(prop("Footprint", fp or "", x, y, hide=True))
        node.append(prop("Datasheet", kilib.prop(sym, "Datasheet") or "~", x, y, hide=True))
        for num in kilib.pins(sym):
            node.append(["pin", Q(num), ["uuid", uid("pin", ref, num)]])
        node.append(["instances", ["project", Q(PROJECT),
                                   ["path", Q("/" + ROOT), ["reference", Q(ref)], ["unit", "1"]]]])
        self.items.append(node)

    def power(self, net, x, y, dx, dy):
        """Power symbol whose pin sits at (x, y), body pointing along (dx, dy)."""
        self.npwr += 1
        down = net == "GND"
        # GND's body hangs down at rot 0, the supply symbols point up
        base = (0, 1) if down else (0, -1)
        deg = next(d for d in (0, 90, 180, 270)
                   if tuple(round(v) for v in rot(base[0], -base[1], d)) == (dx, dy))
        ref = "#PWR%02d" % self.npwr
        sym = self.lib("power:" + net)
        lp = first([p for p in find(sym, "property") if p[1] == "Value"][0], "at")
        ox, oy = rot(float(lp[1]), float(lp[2]), deg)
        self.place("power:" + net, ref, net, "", x, y, deg,
                   fields={"Value": (x + ox, y + oy, None)}, power=True)

    def flag(self, net, x, y):
        self.npwr += 1
        ref = "#FLG%02d" % self.npwr
        if net == "GND":
            self.place("power:PWR_FLAG", ref, "PWR_FLAG", "", x, y, 0, power=True)
            self.power(net, x, y, 0, 1)
        else:
            self.place("power:PWR_FLAG", ref, "PWR_FLAG", "", x + U * 4, y, 0, power=True)
            self.items.append(wire((x, y), (x + U * 4, y)))
            self.power(net, x, y, 0, -1)


def two_pin_fields(x, y, deg, sym_deg):
    if deg in (0, 180):     # drawn vertically
        # a 90/270 symbol's field is drawn at 180 and normalised back to 0, which
        # also mirrors its justification -- ask for the opposite to get "left"
        j = "right" if sym_deg in (90, 270) else "left"
        return {"Reference": (x + 2.54, y - 1.27, j), "Value": (x + 2.54, y + 1.27, j)}
    return {"Reference": (x, y - 2.54, None), "Value": (x, y + 2.54, None)}


def build(path):
    sh = Sheet()
    netpins = design.nets()
    geo = {}
    for ref, lib_id, val, fp, conns, at, _pcb in design.PARTS:
        sym = sh.lib(lib_id)
        x, y = at[0] * U, at[1] * U
        vertical_2pin = lib_id.split(":")[1] in ("R", "C", "C_Polarized")
        horiz_2pin = lib_id.split(":")[1] in ("LED", "SW_Push", "SolderJumper_2_Open") \
            or lib_id.startswith("Diode:")
        fields = None
        if vertical_2pin or horiz_2pin:
            d = at[2] if vertical_2pin else (at[2] + 90) % 360
            fields = two_pin_fields(x, y, d, at[2])
        sh.place(lib_id, ref, val, fp, x, y, at[2], fields)
        geo[ref] = pin_geom(sym, at)

    # a pin's net, with stacked numbers resolved back to the symbol pin
    def net_of(ref, pin):
        for p, n in next(c for rf, _l, _v, _f, c, _a, _p in design.PARTS if rf == ref).items():
            if p == pin:
                return n
        return None

    linked = {}
    for group in design.LINKS:
        for i, pr in enumerate(group):
            linked[pr] = (group, i)

    def stub_end(ref, pin):
        x, y, dx, dy, _t = geo[ref][pin]
        return (x + dx * STUB, y + dy * STUB)

    for group in design.LINKS:
        hub = stub_end(*group[0])
        for ref, pin in group:
            x, y = geo[ref][pin][:2]
            end = stub_end(ref, pin)
            sh.items.append(wire((x, y), end))
            if (ref, pin) != group[0]:
                if end[0] != hub[0] and end[1] != hub[1]:
                    corner = (hub[0], end[1])
                    sh.items.append(wire(end, corner))
                    sh.items.append(wire(corner, hub))
                elif end != hub:
                    sh.items.append(wire(end, hub))
        if len(group) > 2:
            sh.items.append(["junction", ["at", r(hub[0]), r(hub[1])], ["diameter", "0"],
                             ["color", "0", "0", "0", "0"], ["uuid", uid("j", *hub)]])

    for ref, lib_id, _val, _fp, conns, _at, _pcb in design.PARTS:
        seen = set()
        for pin, (x, y, dx, dy, typ) in geo[ref].items():
            if (x, y) in seen:      # stacked/hidden duplicates share one end
                continue
            seen.add((x, y))
            net = net_of(ref, pin)
            if net is None:
                if typ != "no_connect":
                    sh.items.append(["no_connect", ["at", r(x), r(y)], ["uuid", uid("nc", ref, pin)]])
                continue
            if (ref, pin) in linked:
                group, i = linked[(ref, pin)]
                # the hub of a wired-only group still gets a label: it names the
                # net, so the PCB and the schematic agree on it (KiCad would
                # otherwise invent "Net-(Q3-G)")
                if i > 0:
                    continue
                ex, ey = stub_end(ref, pin)
            else:
                ex, ey = stub_end(ref, pin)
                sh.items.append(wire((x, y), (ex, ey)))
            if net in design.POWER and dx:
                # a sideways power symbol puts its name on top of the arrow; turn
                # the wire up (supplies) or down (GND) and stand the symbol upright
                vy = 1 if net == "GND" else -1
                ex2 = ex + dx * STUB
                sh.items.append(wire((ex, ey), (ex2, ey)))
                sh.items.append(wire((ex2, ey), (ex2, ey + vy * STUB)))
                sh.power(net, ex2, ey + vy * STUB, 0, vy)
            elif net in design.POWER:
                sh.power(net, ex, ey, dx, dy)
            else:
                sh.items.append(label(net, ex, ey, dx, dy))

    for net, (gx, gy) in design.FLAGS:
        sh.flag(net, gx * U, gy * U)

    for (gx, gy), text, size in design.NOTES:
        sh.items.append(["text", Q(text.replace("\n", "\\n")), ["exclude_from_sim", "no"],
                         ["at", r(gx * U), r(gy * U), "0"],
                         effects(size, "left bottom", bold=size > 2),
                         ["uuid", uid("t", gx, gy)]])
    for (a, b) in design.BOXES:
        sh.items.append(["rectangle", ["start", r(a[0] * U), r(a[1] * U)],
                         ["end", r(b[0] * U), r(b[1] * U)],
                         ["stroke", ["width", "0"], ["type", "dash"]],
                         ["fill", ["type", "none"]], ["uuid", uid("box", a, b)]])

    root = ["kicad_sch", ["version", "20250114"], ["generator", Q("eeschema")],
            ["generator_version", Q("9.0")], ["uuid", Q(ROOT)], ["paper", Q("A3")],
            ["title_block", ["title", Q("SortBots electromagnet driver")],
             ["date", Q("2026-11-24")], ["rev", Q("A")], ["company", Q("SortBots")],
             ["comment", "1", Q("ESP32-WROOM-32E + CH340C + IRLZ44N low-side switch")],
             ["comment", "2", Q("Generated by hardware/magnet_pcb/build.sh from design.py")]],
            ["lib_symbols"] + list(sh.libs.values())]
    root += sh.items
    root.append(["sheet_instances", ["path", Q("/"), ["page", Q("1")]]])
    with open(path, "w") as f:
        f.write(dump(root) + "\n")


if __name__ == "__main__":
    import sys
    build(sys.argv[1] if len(sys.argv) > 1 else PROJECT + ".kicad_sch")
