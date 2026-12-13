#!/usr/bin/env bash
# NVIDIA GEN3C (nv-tlabs/GEN3C) on another machine, for splat/fill.py.
#
#   scripts/gen3c.sh install        set it up on the host (once, ~31 GB, ~15 min)
#   scripts/gen3c.sh run CLIP_DIR   paint CLIP_DIR/cond + mask into CLIP_DIR/frames
#   scripts/gen3c.sh status         is the host reachable and set up?
#
# Run from the machine that trains splats (the workstation). The model is a 7B video
# diffusion model: 29 GB of weights and ~47 GB of memory for one clip, so it lives on
# $SORTBOTS_FIXER_HOST (default: thor, the Jetson Thor, over Tailscale SSH), in the same
# directory and container as Fixer (scripts/fixer.sh, which says why that container and
# not NVIDIA's own): $SORTBOTS_FIXER_DIR/GEN3C, its python dependencies in pydeps-gen3c/
# beside Fixer's, nothing written into the image or onto the host.
#
# One clip (121 frames, 1280x704, 35 steps) is ~26 min on a Jetson Thor (2026-12-07).
# The host does one at a time: a second run started beside the first runs out of memory.
#
# Code Apache-2.0; weights NVIDIA Open Model License, on Hugging Face without a login.
#
# Exit codes: 0 ok, 1 failed, 2 usage, 3 host not reachable or not installed.
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
HOST="${SORTBOTS_FIXER_HOST:-thor}"
DIR="${SORTBOTS_FIXER_DIR:-sortbots-fixer}"
IMAGE="${SORTBOTS_FIXER_IMAGE:-nvcr.io/nvidia/vllm:25.10-py3}"
NAME="$(basename "$DIR")"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=10 "$HOST")
# The checkout the patch below was made against.
COMMIT=db2ffe12ced12ddafcec5e0422ee46ce8520746b
# Set per exec, not on the container: fixer.sh may have made it, with its own PYTHONPATH.
PYPATH=/work/pydeps-gen3c:/work/GEN3C:/work/pydeps

die() { echo "[gen3c] $1" >&2; exit "${2:-1}"; }

# --no-deps and pinned, as in fixer.sh: the image's torch and transformer_engine are the
# ones built for this machine. retinaface-py, not PyPI's `retinaface` (that one drags in
# tensorflow); imageio-ffmpeg because the image's imageio cannot write mp4 without it and
# GEN3C imports its video writer at module load (2026-12-07).
DEPS="warp-lang==1.7.2 mediapy einops hydra-core==1.3.2 omegaconf==2.3.0 antlr4-python3-runtime==4.9.3 \
loguru megatron-core==0.10.0 diffusers==0.32.2 better-profanity nltk iopath portalocker termcolor attrs \
peft==0.14.0 boto3 botocore s3transfer jmespath retinaface-py==0.0.2 imageio-ffmpeg"

container_up() {
  "${SSH[@]}" "docker start $NAME >/dev/null 2>&1 || docker run -d --name $NAME --runtime nvidia --ipc=host \
    -v \$HOME/$DIR:/work -e PYTHONPATH=/work/pydeps:/work/Fixer/src -e HF_HOME=/work/hf $IMAGE sleep infinity >/dev/null"
}

cmd_status() {
  "${SSH[@]}" true 2>/dev/null || die "$HOST not reachable over ssh" 3
  "${SSH[@]}" "test -f $DIR/GEN3C/checkpoints/GEN3C-Cosmos-7B/model.pt && test -d $DIR/pydeps-gen3c/warp \
      && test -f $DIR/GEN3C/checkpoints/Cosmos-Tokenize1-CV8x8x8-720p/decoder.jit" \
    || die "not installed on $HOST:$DIR (scripts/gen3c.sh install)" 3
  echo "[gen3c] installed on $HOST:~/$DIR/GEN3C (container $NAME, image $IMAGE)"
}

cmd_install() {
  "${SSH[@]}" true 2>/dev/null || die "$HOST not reachable over ssh" 3
  "${SSH[@]}" "set -e; mkdir -p $DIR; cd $DIR; [ -d GEN3C ] || { git clone -q https://github.com/nv-tlabs/GEN3C && git -C GEN3C checkout -q $COMMIT; }" \
    || die "could not fetch nv-tlabs/GEN3C on $HOST"
  # transformer_engine 2.x (the image's) moved apply_rotary_pos_emb, and the prompt
  # upsampler imports an autoregressive model that needs 1.x; neither is used here.
  # splat/gen3c.patch is those imports and nothing else. Applied once: --check fails on a
  # checkout that already has it, and --reverse --check then says so.
  "${SSH[@]}" "cat > $DIR/gen3c.patch" < "$REPO_ROOT/splat/gen3c.patch" \
    && "${SSH[@]}" "cd $DIR/GEN3C && { git apply --reverse --check ../gen3c.patch 2>/dev/null || git apply ../gen3c.patch; }" \
    || die "could not patch GEN3C on $HOST (is it at $COMMIT?)"
  container_up || die "could not start a container from $IMAGE on $HOST"
  "${SSH[@]}" "docker exec $NAME pip install -q --root-user-action=ignore --target /work/pydeps-gen3c --no-deps $DEPS 2>&1 | grep -v 'already exists' | tail -3; exit \${PIPESTATUS[0]}" \
    || die "pip install failed in the container"
  # 27 GB + 1.8 GB, ungated. The pipeline asks for the checkpoint as Gen3C-..., the
  # repository is named GEN3C-...: a link, not a second copy.
  "${SSH[@]}" "docker exec -w /work/GEN3C $NAME bash -c 'set -e
      test -f checkpoints/GEN3C-Cosmos-7B/model.pt || hf download nvidia/GEN3C-Cosmos-7B model.pt config.json --local-dir checkpoints/GEN3C-Cosmos-7B >/dev/null
      test -f checkpoints/Cosmos-Tokenize1-CV8x8x8-720p/decoder.jit || hf download nvidia/Cosmos-Tokenize1-CV8x8x8-720p --local-dir checkpoints/Cosmos-Tokenize1-CV8x8x8-720p >/dev/null
      ln -sfn GEN3C-Cosmos-7B checkpoints/Gen3C-Cosmos-7B'" \
    || die "weights download failed"
  "${SSH[@]}" "docker exec -w /work/GEN3C -e PYTHONPATH=$PYPATH $NAME python3 -c 'from cosmos_predict1.diffusion.inference.gen3c_pipeline import Gen3cPipeline' 2>&1 | grep -v '^Megatron' | tail -3; exit \${PIPESTATUS[0]}" \
    || die "GEN3C does not import in the container (see above)"
  echo "[gen3c] installed on $HOST:~/$DIR/GEN3C"
}

# SORTBOTS_FIXER_HOST=local: this IS the container on the host (scripts/splat_gpu.sh runs
# fill.py in it on the Jetson Thor, 2026-12-12), so there is nobody to ssh to and nothing
# to copy: the clip is painted where it lies.
cmd_run_local() {
  local clip="$1" g="${SORTBOTS_GEN3C_DIR:-/work/GEN3C}" deps="${SORTBOTS_GEN3C_DEPS:-/work}"
  [[ -f "$g/checkpoints/GEN3C-Cosmos-7B/model.pt" ]] || die "no GEN3C at $g (is this the fixer container?)" 3
  (cd "$g" && PYTHONPATH="$deps/pydeps-gen3c:$g:$deps/pydeps" python3 "$REPO_ROOT/splat/gen3c_clip.py" "$clip" 2>&1 \
      | tr '\r' '\n' | grep -v '^$' | tail -3; exit "${PIPESTATUS[0]}") || die "gen3c failed"
  echo "[gen3c] $(find "$clip/frames" -maxdepth 1 -name '*.png' | wc -l) frames painted here"
}

cmd_run() {
  local clip="${1:-}"
  [[ -d "$clip/cond" && -d "$clip/mask" ]] || die "usage: gen3c.sh run CLIP_DIR (with cond/ and mask/)" 2
  if [[ "$HOST" == "local" ]]; then cmd_run_local "$clip"; return; fi
  cmd_status >/dev/null || exit 3
  container_up || die "could not start the container on $HOST"
  local run="runs/gen3c-$(date -u +%Y%m%dT%H%M%SZ)-$$"
  "${SSH[@]}" "mkdir -p $DIR/$run" || die "could not make $HOST:$DIR/$run"
  rsync -a -e "ssh -o BatchMode=yes" "$clip/cond" "$clip/mask" "$REPO_ROOT/splat/gen3c_clip.py" "$HOST:$DIR/$run/" \
    || die "could not send the clip to $HOST"
  local rc=0
  "${SSH[@]}" "docker exec -w /work/GEN3C -e PYTHONPATH=$PYPATH $NAME python3 /work/$run/gen3c_clip.py /work/$run 2>&1 \
      | tr '\r' '\n' | grep -v '^\$' | tail -3; exit \${PIPESTATUS[0]}" || rc=1
  (( rc == 0 )) && { rsync -a -e "ssh -o BatchMode=yes" "$HOST:$DIR/$run/frames" "$clip"/ || rc=1; }
  # The container writes as root: remove the run from inside it.
  "${SSH[@]}" "docker exec $NAME rm -rf /work/$run" || true
  (( rc == 0 )) || die "gen3c failed on $HOST"
  echo "[gen3c] $(find "$clip/frames" -maxdepth 1 -name '*.png' | wc -l) frames painted on $HOST"
}

case "${1:-}" in
  install) cmd_install;;
  run)     shift; cmd_run "$@";;
  status)  cmd_status;;
  *)       die "usage: gen3c.sh install | run CLIP_DIR | status" 2;;
esac
