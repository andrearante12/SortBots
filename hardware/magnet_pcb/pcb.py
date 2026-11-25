"""Build magnet_driver.kicad_pcb from design.py, in two passes around the
autorouter (build.sh runs Freerouting between them, on the host's java):

    python3 pcb.py place  BOARD DSN   footprints, nets, outline, GND plane -> .dsn
    python3 pcb.py finish BOARD SES   import the routes, pour + fill both GND zones

Footprints carry their schematic symbol's UUID path, so KiCad's
schematic-parity DRC (and "Update PCB from Schematic") sees one design.
"""
import json
import os
import sys

import pcbnew

import design
import kilib
import sch

OX, OY = 100.0, 100.0           # board's top-left corner on the page, mm


def mm(v):
    return pcbnew.FromMM(v)


def pt(x, y):
    return pcbnew.VECTOR2I(mm(OX + x), mm(OY + y))


# Net classes and design rules live in the project file, not the board: written
# here and loaded with the board, or DRC falls back to KiCad's blanket defaults.
# 0.15 mm clearance is inside every common fab's 2-layer minimum (JLC/PCBWay
# 0.127). The USB-C's 0.5 mm-pitch signal pads only admit a 0.2 mm track, so
# the USB nets and VBUS get their own narrower classes.
CLASSES = {  # name: (track, clearance, via, drill, nets)
    "Default": (0.25, 0.15, 0.6, 0.3, []),
    "Power": (0.8, 0.2, 0.8, 0.4, design.POWER_NETS),
    "3V3": (0.5, 0.2, 0.8, 0.4, ["+3V3"]),
    "VBUS": (0.4, 0.15, 0.8, 0.4, ["VBUS"]),
    "USB": (0.2, 0.15, 0.6, 0.3, ["USB_DP", "USB_DM", "CC1", "CC2"]),
}
RULES = {
    "min_clearance": 0.15, "min_track_width": 0.15, "min_via_diameter": 0.5,
    "min_via_annular_width": 0.1, "min_through_hole_diameter": 0.2,  # ESP32 EP vias
    "min_hole_clearance": 0.25, "min_hole_to_hole": 0.25, "min_copper_edge_clearance": 0.3,
    "min_silk_clearance": 0.0, "min_text_height": 0.6, "min_text_thickness": 0.1,
}


def write_project(pro_path, template):
    with open(template) as f:
        pro = json.load(f)
    classes = []
    for prio, (name, (track, clear, via, drill, _n)) in enumerate(CLASSES.items()):
        classes.append({
            "name": name, "clearance": clear, "track_width": track,
            "via_diameter": via, "via_drill": drill,
            "microvia_diameter": 0.3, "microvia_drill": 0.1,
            "diff_pair_width": 0.2, "diff_pair_gap": 0.25, "diff_pair_via_gap": 0.25,
            "wire_width": 6, "bus_width": 12, "line_style": 0,
            "pcb_color": "rgba(0, 0, 0, 0.000)", "schematic_color": "rgba(0, 0, 0, 0.000)",
            "priority": 2147483647 if name == "Default" else prio,
        })
    pro["net_settings"] = {
        "classes": classes, "meta": {"version": 4},
        "netclass_patterns": [{"netclass": name, "pattern": design.board_net(n)}
                              for name, c in CLASSES.items() for n in c[4]],
    }
    ds = pro.setdefault("board", {}).setdefault("design_settings", {})
    ds.setdefault("rules", {}).update(RULES)
    pro["meta"]["filename"] = os.path.basename(pro_path)
    with open(pro_path, "w") as f:
        json.dump(pro, f, indent=2)


def outline(board):
    w, h, r = design.BOARD_W, design.BOARD_H, 3.0
    segs = [((r, 0), (w - r, 0)), ((w, r), (w, h - r)),
            ((w - r, h), (r, h)), ((0, h - r), (0, r))]
    for a, b in segs:
        s = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(pt(*a))
        s.SetEnd(pt(*b))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(mm(0.1))
        board.Add(s)
    for cx, cy, a0 in ((r, r, 180), (w - r, r, 270), (w - r, h - r, 0), (r, h - r, 90)):
        s = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_ARC)
        s.SetCenter(pt(cx, cy))
        import math
        t = math.radians(a0)
        s.SetStart(pt(cx + r * math.cos(t), cy + r * math.sin(t)))
        s.SetArcAngleAndEnd(pcbnew.EDA_ANGLE(90, pcbnew.DEGREES_T), True)
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(mm(0.1))
        board.Add(s)


def zone(board, layer, net):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNet(net)
    inset = 0.3
    poly = z.Outline()
    poly.NewOutline()
    for x, y in ((inset, inset), (design.BOARD_W - inset, inset),
                 (design.BOARD_W - inset, design.BOARD_H - inset), (inset, design.BOARD_H - inset)):
        poly.Append(mm(OX + x), mm(OY + y))
    z.SetLocalClearance(mm(0.3))
    z.SetMinThickness(mm(0.25))
    z.SetThermalReliefGap(mm(0.4))
    z.SetThermalReliefSpokeWidth(mm(0.5))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetIsFilled(False)
    board.Add(z)
    return z


def silk(board, text, x, y, size=1.0, layer=pcbnew.F_SilkS, bold=False):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(text)
    t.SetPosition(pt(x, y))
    t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size)))
    t.SetTextThickness(mm(size * (0.2 if bold else 0.15)))
    if layer == pcbnew.B_SilkS:
        t.SetMirrored(True)
    board.Add(t)


SILK = [
    # text, x, y, size, layer
    ("+5V", 8.6, 37.4, 0.9, "F"), ("GND", 16.4, 37.4, 0.9, "F"),
    ("MAG+", 57.4, 37.2, 0.9, "F"), ("MAG-", 65.7, 37.2, 0.9, "F"),
    ("SEAT", 66, 16.2, 0.8, "F"), ("RST", 38.2, 23, 0.8, "F"), ("BOOT", 38.6, 31, 0.8, "F"),
    ("MAG FROM USB", 32.6, 38.5, 0.7, "F"), ("ON", 60.6, 33, 0.8, "F"), ("PWR", 13.5, 9, 0.8, "F"),
    ("SortBots magnet driver", 35, 20, 2.0, "B"), ("rev A  2026-11", 35, 24, 1.2, "B"),
    ("D26 -> IRLZ44N   D27 <- seat switch", 35, 28, 1.0, "B"),
    ("5V IN: logic + magnet (VMAG)   JP1: magnet from USB", 35, 31, 1.0, "B"),
]


# Reference designators the footprint's default spot puts on a neighbour's pads
# or silk (board coordinates, mm)
REF_POS = {"R8": (38.9, 45), "U2": (20.5, 33.5), "C2": (27.7, 34)}


def place(board_path, dsn_path, template):
    write_project(os.path.splitext(board_path)[0] + ".kicad_pro", template)
    with open(board_path, "w") as f:
        f.write("(kicad_pcb (version 20240108) (generator \"pcbnew\"))\n")
    board = pcbnew.LoadBoard(board_path)     # picks up the .kicad_pro beside it
    fpdir = kilib.lib_dir(kilib.FP_DIRS)
    netinfo = {}
    for name in sorted(design.nets()):
        n = pcbnew.NETINFO_ITEM(board, design.board_net(name))
        board.Add(n)
        netinfo[name] = n
    pads = {}
    for net, members in design.nets().items():
        for ref, pad in members:
            pads[(ref, pad)] = net
    for ref, lib_id, val, fp_id, _c, _s, (x, y, deg) in design.PARTS:
        lib, name = fp_id.split(":")
        fp = pcbnew.FootprintLoad(os.path.join(fpdir, lib + ".pretty"), name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(ref)
        fp.SetValue(val)
        fp.SetPath(pcbnew.KIID_PATH("/" + str(sch.uid("sym", ref))))
        fp.SetPosition(pt(x, y))
        fp.SetOrientationDegrees(deg)
        for p in fp.Pads():
            net = pads.get((ref, p.GetNumber()))
            if net:
                p.SetNet(netinfo[net])
        if ref in REF_POS:
            fp.Reference().SetPosition(pt(*REF_POS[ref]))
        fp.Value().SetVisible(False)        # refs only: values crowd a board this dense
        ds = kilib.prop(kilib.symbol(lib_id), "Datasheet")
        for fld in fp.GetFields():
            if fld.GetName() == "Datasheet" and ds and ds != "~":
                fld.SetText(ds)
        board.Add(fp)
    outline(board)
    zone(board, pcbnew.B_Cu, netinfo["GND"])
    for text, x, y, size, side in SILK:
        silk(board, text, x, y, size, pcbnew.F_SilkS if side == "F" else pcbnew.B_SilkS,
             bold=size >= 2)
    # KiCad names every unconnected pin's net "unconnected-(REF-PIN-PadN)";
    # leaving those pads netless fails schematic parity
    pinname = {}
    for ref, lib_id, *_ in design.PARTS:
        for num, (name, *_r) in kilib.pins(kilib.symbol(lib_id)).items():
            pinname[(ref, num)] = name
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        for p in fp.Pads():
            key = (ref, p.GetNumber())
            if p.GetNetCode() <= 0 and key in pinname:
                n = pcbnew.NETINFO_ITEM(board, "unconnected-(%s-%s-Pad%s)" % (ref, pinname[key], key[1]))
                board.Add(n)
                p.SetNet(n)
    board.BuildConnectivity()
    pcbnew.SaveBoard(board_path, board)
    if not pcbnew.ExportSpecctraDSN(board, dsn_path):
        raise SystemExit("DSN export failed")


def finish(board_path, ses_path):
    board = pcbnew.LoadBoard(board_path)
    if not pcbnew.ImportSpecctraSES(board, ses_path):
        raise SystemExit("SES import failed")
    # Freerouting necks a track down to squeeze past pads (0.125 mm on GATE
    # between R7 and R8, 2026-11-24), below the fab rule. Bring those up to the
    # rule only: back to the full class width collides at the USB-C's fine-pitch
    # pads, where the necked GND/VBUS entries are what makes them fit at all.
    floor = mm(RULES["min_track_width"])
    for t in board.GetTracks():
        if t.GetClass() == "PCB_TRACK" and t.GetWidth() < floor:
            t.SetWidth(floor)
    gnd = board.FindNet("GND")
    zone(board, pcbnew.F_Cu, gnd)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(board_path, board)


if __name__ == "__main__":
    {"place": place, "finish": finish}[sys.argv[1]](*sys.argv[2:])
