"""The magnet driver board: every part, its nets, and where it sits on the
schematic and the PCB. sch.py and pcb.py both read this, so the schematic and
the board can't disagree about a connection.

The circuit is the one docs/magnet.md describes, moved off the dev board:

  USB-C -> CH340C (3.3 V I/O) -> ESP32-WROOM-32E UART0, with the DevKit's
  two-transistor DTR/RTS auto-reset, so scripts/magnet.py and mpremote behave
  exactly as with the 30-pin dev board -- including "opening the port resets
  the ESP32" (docs/magnet.md), which is that circuit, not a bug.

  D26 -> 220R -> IRLZ44N gate, 10k gate pulldown (D26 floats through reset and
  boot; without the pulldown the magnet can pulse on at power-up), magnet
  between VMAG and the drain, 1N4007 flyback across it, an LED that lights
  while the coil is energised.

Power: USB VBUS and the J2 screw terminal (VMAG) are diode-ORed into +5V for
the 3.3 V LDO, so the logic runs from either. The magnet always runs from
VMAG; bridge JP1 to feed VMAG from USB instead (the coil is 14 ohm, 0.36 A --
inside a USB port's 500 mA, but the SS34 drop leaves it ~4.6 V).

D27 / J4 is the seat microswitch from hardware/magnet_effector (the "held"
signal docs/manipulation.md wants); the firmware doesn't read it yet.

Coordinates: schematic `at` is in 2.54 mm grid units on an A3 sheet; PCB `pcb`
is mm from the board's top-left corner, rotation in degrees.
"""

BOARD_W, BOARD_H = 70.0, 50.0

R0805 = "Resistor_SMD:R_0805_2012Metric"
C0805 = "Capacitor_SMD:C_0805_2012Metric"
LED0805 = "LED_SMD:LED_0805_2012Metric"
TERM = "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal"

# ref, lib_id, value, footprint, {pin: net}, schematic (x, y, rot), pcb (x, y, rot)
PARTS = [
    # ---- USB-C
    ("J1", "Connector:USB_C_Receptacle_USB2.0_16P", "USB-C",
     "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
     {"A4": "VBUS", "A9": "VBUS", "B4": "VBUS", "B9": "VBUS",
      "A1": "GND", "B1": "GND", "A12": "GND", "B12": "GND", "SH": "GND",
      "A5": "CC1", "B5": "CC2", "A6": "USB_DP", "B6": "USB_DP",
      "A7": "USB_DM", "B7": "USB_DM"},
     (12, 22, 0), (3.6, 25, 270)),
    # 5.1k on each CC pin is what makes a USB-C charger/port offer 5 V at all
    ("R1", "Device:R", "5.1k", R0805, {"1": "CC1", "2": "GND"}, (26, 30, 0), (6.5, 32.5, 0)),
    ("R2", "Device:R", "5.1k", R0805, {"1": "CC2", "2": "GND"}, (30, 30, 0), (6.5, 35.7, 0)),
    ("D1", "Diode:SS34", "SS34", "Diode_SMD:D_SMA", {"2": "VBUS", "1": "+5V"},
     (28, 13, 180), (10, 15, 270)),

    # ---- power
    ("J2", "Connector:Screw_Terminal_01x02", "5V IN", TERM,
     {"1": "VMAG", "2": "GND"}, (50, 22, 0), (10, 44, 0)),
    ("D2", "Diode:SS34", "SS34", "Diode_SMD:D_SMA", {"2": "VMAG", "1": "+5V"},
     (60, 13, 180), (24.5, 43, 0)),
    ("JP1", "Jumper:SolderJumper_2_Open", "MAG FROM USB",
     "Jumper:SolderJumper-2_P1.3mm_Open_Pad1.0x1.5mm",
     {"1": "+5V", "2": "VMAG"}, (60, 22, 0), (26, 38.5, 0)),
    ("C9", "Device:C_Polarized", "100u", "Capacitor_THT:CP_Radial_D6.3mm_P2.50mm",
     {"1": "VMAG", "2": "GND"}, (68, 21, 0), (30.5, 44, 0)),
    ("U2", "Regulator_Linear:AMS1117-3.3", "AMS1117-3.3",
     "Package_TO_SOT_SMD:SOT-223-3_TabPin2",
     {"3": "+5V", "2": "+3V3", "1": "GND"}, (80, 13, 0), (20.5, 33.5, 0)),
    ("C1", "Device:C", "10u", C0805, {"1": "+5V", "2": "GND"}, (74, 21, 0), (13, 34, 90)),
    ("C2", "Device:C", "10u", C0805, {"1": "+3V3", "2": "GND"}, (87, 21, 0), (26, 34, 90)),
    ("R11", "Device:R", "1k", R0805, {"1": "+3V3", "2": "LED_PWR"}, (93, 13, 0), (10, 5, 0)),
    ("D5", "Device:LED", "PWR", LED0805, {"2": "LED_PWR", "1": "GND"}, (93, 20, 90), (10, 9, 0)),

    # ---- USB-UART + auto-reset
    # V3 tied to VCC: at a 3.3 V supply the CH340C's internal regulator is
    # bypassed, and its TXD/DTR/RTS swing 3.3 V -- the ESP32's pins aren't 5 V
    # tolerant, so running it from +5V would need level shifting.
    ("U3", "Interface_USB:CH340C", "CH340C", "Package_SO:SOIC-16_3.9x9.9mm_P1.27mm",
     {"16": "+3V3", "4": "+3V3", "1": "GND", "5": "USB_DP", "6": "USB_DM",
      "2": "ESP_RXD", "3": "ESP_TXD", "13": "DTR", "14": "RTS"},
     (22, 72, 0), (17, 25, 90)),
    ("C3", "Device:C", "100n", C0805, {"1": "+3V3", "2": "GND"}, (12, 66, 0), (17, 18.5, 0)),
    # The DevKit circuit: DTR/RTS both low or both high leaves EN and IO0 alone,
    # so a terminal that asserts both doesn't hold the chip in reset.
    ("Q1", "Transistor_BJT:MMBT3904", "MMBT3904", "Package_TO_SOT_SMD:SOT-23",
     {"1": "Q1_B", "2": "RTS", "3": "EN"}, (42, 70, 0), (26, 6, 0)),
    ("R3", "Device:R", "10k", R0805, {"1": "DTR", "2": "Q1_B"}, (35, 70, 90), (21, 6, 0)),
    ("Q2", "Transistor_BJT:MMBT3904", "MMBT3904", "Package_TO_SOT_SMD:SOT-23",
     {"1": "Q2_B", "2": "DTR", "3": "IO0"}, (42, 85, 0), (26, 11, 0)),
    ("R4", "Device:R", "10k", R0805, {"1": "RTS", "2": "Q2_B"}, (35, 85, 90), (21, 11, 0)),

    # ---- ESP32
    ("U1", "RF_Module:ESP32-WROOM-32E", "ESP32-WROOM-32E", "RF_Module:ESP32-WROOM-32E",
     {"2": "+3V3", "[1,15,38,39]": "GND", "3": "EN", "25": "IO0",
      "35": "ESP_TXD", "34": "ESP_RXD", "11": "MAG_EN", "12": "SEAT_SW"},
     (90, 80, 0), (48, 6.75, 0)),
    ("C5", "Device:C", "10u", C0805, {"1": "+3V3", "2": "GND"}, (95, 59, 0), (36.5, 8.5, 90)),
    ("C6", "Device:C", "100n", C0805, {"1": "+3V3", "2": "GND"}, (99, 59, 0), (36.5, 4.5, 90)),
    # EN RC: Espressif's 10k/1u, holds EN low until 3.3 V has settled
    ("R5", "Device:R", "10k", R0805, {"1": "+3V3", "2": "EN"}, (62, 64, 0), (32.5, 4.5, 90)),
    ("C4", "Device:C", "1u", C0805, {"1": "EN", "2": "GND"}, (72, 74, 0), (32.5, 8.5, 90)),
    ("SW1", "Switch:SW_Push", "RST", "Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A",
     {"1": "EN", "2": "GND"}, (62, 76, 270), (32, 23, 0)),
    ("R6", "Device:R", "10k", R0805, {"1": "+3V3", "2": "IO0"}, (105, 64, 0), (32, 16, 0)),
    ("SW2", "Switch:SW_Push", "BOOT", "Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A",
     {"1": "IO0", "2": "GND"}, (105, 75, 270), (32, 31, 0)),

    # ---- magnet driver
    ("R7", "Device:R", "220", R0805, {"1": "MAG_EN", "2": "GATE"}, (118, 30, 90), (38, 41, 90)),
    # gate pulldown: D26 floats through reset/boot, and a floating IRLZ44N gate
    # half-on is the worst case for the FET (linear region at 0.36 A)
    ("R8", "Device:R", "10k", R0805, {"1": "GATE", "2": "GND"}, (120.5, 34.5, 0), (37, 45, 90)),
    ("Q3", "Transistor_FET:IRLZ44N", "IRLZ44N", "Package_TO_SOT_THT:TO-220-3_Vertical",
     {"1": "GATE", "2": "MAG_LOW", "3": "GND"}, (130, 30, 0), (44, 46, 0)),
    # flyback: without it the coil's turn-off spike (L*di/dt) lands on the drain
    ("D3", "Diode:1N4007", "1N4007", "Diode_THT:D_DO-41_SOD81_P10.16mm_Horizontal",
     {"1": "VMAG", "2": "MAG_LOW"}, (139, 23, 270), (44, 38, 0)),
    ("J3", "Connector:Screw_Terminal_01x02", "MAGNET", TERM,
     {"1": "VMAG", "2": "MAG_LOW"}, (150, 23, 0), (59, 44, 0)),
    ("R9", "Device:R", "1k", R0805, {"1": "VMAG", "2": "LED_MAG"}, (134, 13, 0), (53, 33, 0)),
    ("D4", "Device:LED", "ON", LED0805, {"2": "LED_MAG", "1": "MAG_LOW"},
     (134, 20, 90), (57, 33, 0)),

    # ---- seat switch
    ("J4", "Connector_Generic:Conn_01x02", "SEAT SW",
     "Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical",
     {"1": "SEAT_SW", "2": "GND"}, (155, 66, 0), (66, 23, 90)),
    ("R10", "Device:R", "10k", R0805, {"1": "+3V3", "2": "SEAT_SW"}, (130, 64, 0), (61, 22, 90)),
    ("C7", "Device:C", "100n", C0805, {"1": "SEAT_SW", "2": "GND"}, (140, 70, 0), (61, 26, 90)),

    # ---- mechanical
    ("H1", "Mechanical:MountingHole", "M3", "MountingHole:MountingHole_3.2mm_M3", {},
     (10, 108, 0), (3.5, 3.5, 0)),
    ("H2", "Mechanical:MountingHole", "M3", "MountingHole:MountingHole_3.2mm_M3", {},
     (16, 108, 0), (3.5, 46.5, 0)),
    ("H3", "Mechanical:MountingHole", "M3", "MountingHole:MountingHole_3.2mm_M3", {},
     (22, 108, 0), (66.5, 10, 0)),
    ("H4", "Mechanical:MountingHole", "M3", "MountingHole:MountingHole_3.2mm_M3", {},
     (28, 108, 0), (66.5, 33, 0)),
]

# Pins drawn wired together on the schematic instead of labelled. The first pin
# of each group is the hub; a net whose every pin is in one group gets no label.
LINKS = [
    [("R11", "2"), ("D5", "2")],
    [("R3", "2"), ("Q1", "1")],
    [("R4", "2"), ("Q2", "1")],
    [("R7", "2"), ("Q3", "1"), ("R8", "1")],
    [("R9", "2"), ("D4", "2")],
    [("U3", "16"), ("U3", "4")],
]

# PWR_FLAG: these nets are fed through passive pins (diodes, connectors) that
# ERC can't see as a source.
FLAGS = [("VBUS", (50, 34)), ("+5V", (62, 34)), ("GND", (76, 35))]

# Pin-type overrides on the embedded symbol copy. CH340C V3 is "power_out" in the
# stock symbol (it's the internal 3.3 V regulator's output), but with VCC at 3.3 V
# the datasheet ties it to VCC and it is fed, not feeding -- left as power_out,
# ERC flags it against the LDO's output on the same net.
PIN_TYPES = {("Interface_USB:CH340C", "4"): "power_in"}

# Nets drawn as power symbols; every other net is a label.
POWER = {"GND", "+3V3", "+5V", "VBUS"}

# Wide traces for the coil and supply path. The coil only pulls 0.36 A, but the
# flyback current flows here too and wide copper is free on a board this empty.
POWER_NETS = ["GND", "VMAG", "MAG_LOW", "+5V"]

NOTES = [
    ((6, 5), "USB-C input", 2.5),
    ((46, 5), "Power: USB and 5V IN diode-ORed into the 3.3 V LDO", 2.5),
    ((6, 56), "USB-UART + DevKit auto-reset (DTR/RTS -> EN/IO0)", 2.5),
    ((56, 56), "ESP32-WROOM-32E", 2.5),
    ((102, 5), "Electromagnet driver (D26)", 2.5),
    ((114, 56), "Seat microswitch (D27)", 2.5),
    ((46, 40), "Magnet supply = VMAG (J2). Bridge JP1 to run it from USB instead\n"
               "(14 ohm coil, 0.36 A; ~4.6 V after the SS34).", 1.5),
    ((102, 42), "Coil 14 ohm / 0.36 A at 5 V. IRLZ44N is fully on from the 3.3 V pin\n"
                "at this current (it replaced the S8050, which didn't saturate).\n"
                "R8 keeps the gate low while D26 floats through reset and boot.", 1.5),
    ((6, 100), "Opening the serial port pulses EN through Q1, the same as the 30-pin\n"
               "DevKit: the magnet drops and the ESP32 reboots (~2 s). See docs/magnet.md.", 1.5),
]

BOXES = [((4, 3), (40, 50)), ((42, 3), (98, 50)), ((100, 3), (161, 50)),
         ((4, 53), (52, 112)), ((54, 53), (110, 112)), ((112, 53), (161, 96))]


def board_net(net):
    """The name KiCad gives a net: a sheet-local label is prefixed with the sheet
    path ("/"), a power symbol's net is global and bare."""
    return net if net in POWER else "/" + net


def nets():
    """{net: [(ref, pad), ...]} with stacked pins ("[1,15,38,39]") expanded."""
    out = {}
    for ref, _lib, _val, _fp, conns, _s, _p in PARTS:
        for pin, net in conns.items():
            pads = pin.strip("[]").split(",") if pin.startswith("[") else [pin]
            for pad in pads:
                out.setdefault(net, []).append((ref, pad))
    return out
