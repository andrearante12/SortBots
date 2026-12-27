#!/usr/bin/env bash
# Regenerate the magnet driver board from design.py: schematic, ERC, placement,
# autoroute, GND pour, DRC (with schematic parity), fab outputs and renders.
#
#   hardware/magnet_pcb/build.sh            everything
#   hardware/magnet_pcb/build.sh --no-route keep the committed routing (sch + DRC + outputs)
#
# Needs KiCad 10 as a flatpak (org.kicad.KiCad + its Symbols/Footprints/Packages3D
# extensions) and java for Freerouting, which has no KiCad-side equivalent:
# KiCad dropped its built-in autorouter. The jar is fetched once into build/.
#
# Committed: magnet_driver.kicad_{pro,sch,pcb}. Everything else lands in build/
# (gitignored): gerbers zip, BOM, placement, renders, ERC/DRC reports.
#
# Exit 0 = clean ERC and DRC, 1 = a check failed (reports in build/).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="$HERE/build"
NAME=magnet_driver
FR_VER=2.5.0
FR_JAR="$OUT/freerouting-$FR_VER.jar"
ROUTE=1
[[ "${1:-}" == "--no-route" ]] && ROUTE=0

mkdir -p "$OUT"
cd "$HERE"
# KiCad's own python (pcbnew) only exists inside the flatpak
kc() { flatpak run --command="$1" org.kicad.KiCad "${@:2}"; }

if ! flatpak info org.kicad.KiCad >/dev/null 2>&1; then
  echo "KiCad flatpak missing: flatpak install --user flathub org.kicad.KiCad" >&2
  exit 1
fi
# A fresh flatpak has no global library tables until the GUI's first run, and
# ERC then reports every symbol as "library not configured".
CFG="$HOME/.var/app/org.kicad.KiCad/config/kicad/10.0"
mkdir -p "$CFG"
for t in sym-lib-table fp-lib-table; do
  [[ -e "$CFG/$t" ]] || kc sh -c "cp /app/extensions/Library/template/$t '$CFG/'"
done

echo "== schematic"
kc python3 sch.py "$NAME.kicad_sch"
kc kicad-cli sch erc --exit-code-violations -o "$OUT/erc.rpt" "$NAME.kicad_sch" || {
  echo "ERC failed: $OUT/erc.rpt" >&2; exit 1; }

if (( ROUTE )); then
  echo "== place"
  kc python3 pcb.py place "$NAME.kicad_pcb" "$OUT/$NAME.dsn" \
    /app/extensions/Library/template/kicad.kicad_pro
  if [[ ! -s "$FR_JAR" ]]; then
    curl -sSfL -o "$FR_JAR" \
      "https://github.com/freerouting/freerouting/releases/download/v$FR_VER/freerouting-$FR_VER.jar"
  fi
  echo "== route (freerouting $FR_VER)"
  java -jar "$FR_JAR" -de "$OUT/$NAME.dsn" -do "$OUT/$NAME.ses" -mp 40 \
    --gui.enabled=false 2>&1 | grep -E "stage completed" || true
  echo "== pour"
  kc python3 pcb.py finish "$NAME.kicad_pcb" "$OUT/$NAME.ses"
fi

echo "== DRC"
# errors gate the build; warnings (the USB-C shell's silk crossing the board
# edge, which is where that connector is meant to sit) are reported only
kc kicad-cli pcb drc --schematic-parity --severity-all -o "$OUT/drc.rpt" "$NAME.kicad_pcb" | tail -3
kc kicad-cli pcb drc --schematic-parity --severity-error --exit-code-violations \
  -o "$OUT/drc-errors.rpt" "$NAME.kicad_pcb" >/dev/null || {
  echo "DRC failed: $OUT/drc-errors.rpt" >&2; exit 1; }

echo "== fab outputs"
rm -rf "$OUT/gerbers" && mkdir -p "$OUT/gerbers"
kc kicad-cli pcb export gerbers -o "$OUT/gerbers/" "$NAME.kicad_pcb" >/dev/null
kc kicad-cli pcb export drill -o "$OUT/gerbers/" "$NAME.kicad_pcb" >/dev/null
(cd "$OUT/gerbers" && rm -f "../${NAME}_gerbers.zip" && zip -q "../${NAME}_gerbers.zip" ./*)
kc kicad-cli sch export bom -o "$OUT/${NAME}_bom.csv" \
  --fields 'Reference,Value,Footprint,${QUANTITY}' --group-by Value,Footprint \
  --exclude-dnp "$NAME.kicad_sch" >/dev/null
kc kicad-cli pcb export pos --format csv --units mm --smd-only \
  -o "$OUT/${NAME}_pos.csv" "$NAME.kicad_pcb" >/dev/null

echo "== renders"
kc kicad-cli sch export pdf -o "$OUT/$NAME-schematic.pdf" "$NAME.kicad_sch" >/dev/null
kc pdftoppm -png -r 150 -singlefile "$OUT/$NAME-schematic.pdf" "$OUT/$NAME-schematic"
for side in top bottom; do
  kc kicad-cli pcb render --side "$side" --width 2000 --height 1500 --quality high \
    --background opaque -o "$OUT/$NAME-$side.png" "$NAME.kicad_pcb" >/dev/null
done
kc kicad-cli pcb render --width 2000 --height 1500 --quality high --background opaque \
  --rotate '-40,0,30' --zoom 1.1 -o "$OUT/$NAME-iso.png" "$NAME.kicad_pcb" >/dev/null
kc kicad-cli pcb export pdf --mode-single --layers F.Cu,F.Mask,F.SilkS,Edge.Cuts \
  -o "$OUT/$NAME-layout-front.pdf" "$NAME.kicad_pcb" >/dev/null
kc kicad-cli pcb export pdf --mode-single --layers B.Cu,B.SilkS,Edge.Cuts --mirror \
  -o "$OUT/$NAME-layout-back.pdf" "$NAME.kicad_pcb" >/dev/null
echo "OK  $OUT"
