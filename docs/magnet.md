# Electromagnet (ESP32 driver)

The magnet is switched by an ESP32 dev board (30-pin, CP2102) running MicroPython, not by the
Jetson's header: pins 7 and 29 stayed at 0 V under `gpioset` on this Jetson even unloaded
(2026-11-06; `jetson-io` showed them `unused`, cause not found). The Jetson only sends text
commands over USB.

```bash
scripts/magnet.py status
scripts/magnet.py pulse 2        # on 2 s, then off (off even on Ctrl-C)
scripts/magnet.py on 10          # on for 10 s (firmware cap 30 s); stays on after the script exits
scripts/magnet.py off
```

Runs in the `lerobot` env (pyserial). Firmware: `hardware/magnet_esp32/main.py`.

## Circuit

ESP32 D26 → 220 Ω → IRLZ44N gate (10 kΩ gate→source pulldown, so the magnet stays off while
D26 floats through reset and boot); magnet between +5 V and the drain; 1N400x flyback diode
across the magnet, stripe on the +5 V side; source, supply − and ESP32 GND joined. Coil
measures 14 Ω (0.36 A). The IRLZ44N replaced an S8050, which didn't saturate from a 3.3 V
pin at this current and ran hot.

## PCB

`hardware/magnet_pcb/` is that circuit on one 70 × 50 mm, 2-layer board, so the dev board and
the hand wiring go away: an ESP32-WROOM-32E, a CH340C USB-serial chip wired with the DevKit's
DTR/RTS auto-reset (so `scripts/magnet.py` and `mpremote` behave exactly as above, including the
reset on port open), an AMS1117-3.3, and the IRLZ44N stage with an "ON" LED. Two screw terminals:
**5V IN** (powers the magnet and, through a diode, the logic) and **MAGNET**. Bridge solder
jumper **JP1** to run the magnet from USB instead. J4 (JST-XH) takes the effector's seat
microswitch on D27 with a 10 kΩ pullup; the firmware doesn't read it yet.

Nothing in the board is drawn by hand: `design.py` lists every part, net and position, and
`build.sh` regenerates the schematic, autoroutes with Freerouting, pours ground, runs ERC and DRC
(with schematic parity), and writes Gerbers, BOM, placement and renders to `build/`. It needs
KiCad 10 as a flatpak (`flatpak install --user flathub org.kicad.KiCad`) and java. Edit
`design.py`, re-run, then open `magnet_driver.kicad_pro` in KiCad to look. A hand edit in KiCad
is lost on the next `build.sh`, unless you use `--no-route`, which keeps the committed routing.

Not yet built or tested. The firmware is unchanged (still D26), but the USB-serial chip is now a
CH340C, not the dev board's CP2102, so the port may come up as a different `/dev/ttyUSB*`.

## Things that cost time

- **Opening the serial port resets the ESP32** (DTR/RTS wired to EN), so the magnet drops and
  the board needs ~2 s to boot. `scripts/magnet.py` waits for a `ping` reply. A held magnet
  survives only while one process keeps the port open: `on N` then exiting the script is fine,
  but running another `magnet.py` command (which reopens the port) releases it.
- **The firmware caps every `on` at 30 s** (`MAX_ON_S`) and has an optional heartbeat
  watchdog (`HEARTBEAT_S`, off): a watchdog also drops a held package when the Jetson stops
  talking, so enabling it is a choice.
- **Flashing this board**: esptool's stub loader fails here ("no response"); use
  `esptool --port /dev/ttyUSB0 --baud 115200 --no-stub write-flash 0x1000 <ESP32_GENERIC.bin>`.
  `--erase-all` needs the stub, so old data stays in the filesystem partition and MicroPython
  reports "filesystem appears to be corrupted" in a boot loop; wipe it with
  `--no-stub erase-region 0x200000 0x200000` (4 MB flash), then re-flash.
- Copy the firmware with `mpremote connect /dev/ttyUSB0 cp hardware/magnet_esp32/main.py :main.py`,
  then reset the board. Both ttyUSB0 and the arm's ttyACM0 come back `root:dialout 660` after a
  re-plug; `sudo chmod 666` them.
