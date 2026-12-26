#!/usr/bin/env bash
# python3 for the splat worker's GPU stages (train.py, refine.py, fill.py) on a machine
# where the worker itself has no torch: the Jetson Thor. Its system python builds the
# voxel models; the NVIDIA container that already runs Fixer and GEN3C there
# (scripts/fixer.sh, scripts/gen3c.sh: torch built for the board, gsplat in pydeps-train)
# runs these. The worker is told with
#
#   SORTBOTS_SPLAT_GPU_PYTHON=scripts/splat_gpu.sh
#
# and calls this as it would python3: splat_gpu.sh SCRIPT ARGS...
#
# The container sees only $SORTBOTS_FIXER_DIR (as /work), so the checkout and the worker's
# splat directory must both be under it, and a link inside the container makes their host
# paths valid there too: the worker's argv then needs no translating. It writes as root;
# what it wrote under the splat directory is handed back to this user afterwards, or the
# worker could not clean up after a job.
#
# Stopping the worker's job stops this script, not the python inside the container: a
# cancelled training runs on to its end there (2026-12-12, not yet handled).
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd -P)"
DIR="$(cd "${SORTBOTS_FIXER_DIR:-$HOME/sortbots-fixer}" 2>/dev/null && pwd -P)" \
  || { echo "[splat_gpu] no ${SORTBOTS_FIXER_DIR:-$HOME/sortbots-fixer} (scripts/fixer.sh install)" >&2; exit 3; }
NAME="${SORTBOTS_FIXER_NAME:-$(basename "$DIR")}"
SPLATS="${SORTBOTS_SPLAT_DIR:-$DIR/splats}"

case "$REPO_ROOT/" in "$DIR"/*) ;; *) echo "[splat_gpu] the checkout ($REPO_ROOT) must be under $DIR: the container sees nothing else" >&2; exit 2;; esac
case "$SPLATS/" in "$DIR"/*) ;; *) echo "[splat_gpu] SORTBOTS_SPLAT_DIR ($SPLATS) must be under $DIR" >&2; exit 2;; esac

docker start "$NAME" >/dev/null 2>&1 || { echo "[splat_gpu] container $NAME is not there (scripts/fixer.sh install)" >&2; exit 3; }
docker exec "$NAME" bash -c "mkdir -p '$(dirname "$DIR")' && { [ -e '$DIR' ] || ln -s /work '$DIR'; }" \
  || { echo "[splat_gpu] could not link $DIR inside $NAME" >&2; exit 1; }
docker exec -w "$REPO_ROOT" -e PYTHONPATH=/work/pydeps-train:/work/pydeps -e SORTBOTS_FIXER_HOST=local \
  -e PYTHONUNBUFFERED=1 "$NAME" python3 "$@"
rc=$?
docker exec "$NAME" chown -R "$(id -u):$(id -g)" "$SPLATS" 2>/dev/null || true
exit $rc
