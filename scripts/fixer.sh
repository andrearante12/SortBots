#!/usr/bin/env bash
# NVIDIA Fixer (nv-tlabs/Fixer) on another machine, for splat/refine.py.
#
#   scripts/fixer.sh install        set it up on the fixer host (once, ~10 GB, ~10 min)
#   scripts/fixer.sh run IN OUT     repaint IN/*.png into OUT/ (same names)
#   scripts/fixer.sh status         is the host reachable and set up?
#
# Run from the machine that trains splats (the workstation). The model does not fit
# beside training on its 8 GB card, so it lives on $SORTBOTS_FIXER_HOST (default: thor,
# the Jetson Thor, over Tailscale SSH) in $SORTBOTS_FIXER_DIR (default: sortbots-fixer,
# under that user's home) and runs in a container named after that directory.
#
# Not NVIDIA's own container: nvcr.io/nvidia/cosmos/cosmos-predict2-container needs an
# NGC login and has no arm64 build we could find (2026-12-06). Instead any image with a
# CUDA torch and transformer_engine ($SORTBOTS_FIXER_IMAGE; Thor already had
# nvcr.io/nvidia/vllm:25.10-py3), with Fixer's python dependencies installed into the
# directory itself (pydeps/), so nothing is written into the image or onto the host.
#
# Exit codes: 0 ok, 1 failed, 2 usage, 3 host not reachable or not installed.
set -uo pipefail

HOST="${SORTBOTS_FIXER_HOST:-thor}"
DIR="${SORTBOTS_FIXER_DIR:-sortbots-fixer}"
IMAGE="${SORTBOTS_FIXER_IMAGE:-nvcr.io/nvidia/vllm:25.10-py3}"
NAME="$(basename "$DIR")"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=10 "$HOST")
MODEL=/work/Fixer/models/pretrained/pretrained_fixer.pkl

die() { echo "[fixer] $1" >&2; exit "${2:-1}"; }

# Pinned where a newer release broke against the image (2026-12-06): diffusers past
# 0.33 wants a newer huggingface_hub than the image has; hydra-core is the package that
# provides `hydra` (PyPI's `hydra` is something else and does not build); megatron-core
# provides `megatron.core` (PyPI's `megatron` is, again, something else).
DEPS="cosmos-predict2==1.0.9 natsort imageio loguru pandas omegaconf fvcore iopath portalocker \
hydra-core antlr4-python3-runtime==4.9.3 qwen_vl_utils termcolor megatron-core diffusers==0.33.1"

container_up() {
  "${SSH[@]}" "docker start $NAME >/dev/null 2>&1 || docker run -d --name $NAME --runtime nvidia --ipc=host \
    -v \$HOME/$DIR:/work -e PYTHONPATH=/work/pydeps:/work/Fixer/src -e HF_HOME=/work/hf $IMAGE sleep infinity >/dev/null"
}

cmd_status() {
  "${SSH[@]}" true 2>/dev/null || die "$HOST not reachable over ssh" 3
  "${SSH[@]}" "test -f $DIR/Fixer/models/pretrained/pretrained_fixer.pkl && test -d $DIR/pydeps/cosmos_predict2" \
    || die "not installed on $HOST:$DIR (scripts/fixer.sh install)" 3
  echo "[fixer] installed on $HOST:~/$DIR (container $NAME, image $IMAGE)"
}

cmd_install() {
  "${SSH[@]}" true 2>/dev/null || die "$HOST not reachable over ssh" 3
  "${SSH[@]}" "set -e; mkdir -p $DIR; cd $DIR; [ -d Fixer ] || git clone -q --depth 1 https://github.com/nv-tlabs/Fixer" \
    || die "could not fetch nv-tlabs/Fixer on $HOST"
  container_up || die "could not start a container from $IMAGE on $HOST"
  # --no-deps: the image's torch, torchvision and transformer_engine are the ones built
  # for this machine; pip resolving cosmos-predict2's own pins would replace them.
  "${SSH[@]}" "docker exec $NAME pip install -q --root-user-action=ignore --target /work/pydeps --no-deps $DEPS" \
    || die "pip install failed in the container"
  # transformer_engine 2.x moved apply_rotary_pos_emb into .attention.rope.
  "${SSH[@]}" "docker exec -i $NAME python3 - <<'EOF'
import pathlib
p = pathlib.Path('/work/pydeps/cosmos_predict2/models/text2image_dit.py')
s = p.read_text()
old = 'from transformer_engine.pytorch.attention import DotProductAttention, apply_rotary_pos_emb'
if old in s:
    p.write_text(s.replace(old, 'from transformer_engine.pytorch.attention import DotProductAttention\n'
                                'try:\n    from transformer_engine.pytorch.attention import apply_rotary_pos_emb\n'
                                'except ImportError:\n    from transformer_engine.pytorch.attention.rope import apply_rotary_pos_emb'))
EOF" || die "could not patch cosmos_predict2"
  # ~5.5 GB, ungated. The inference script looks for the tokenizer under /work/models.
  "${SSH[@]}" "docker exec -w /work/Fixer $NAME bash -c 'test -f models/pretrained/pretrained_fixer.pkl -a -f models/base/tokenizer_fast.pth -a -f models/base/model_fast_tokenizer.pt || hf download nvidia/Fixer --local-dir models >/dev/null; ln -sfn /work/Fixer/models /work/models'" \
    || die "weights download failed"
  "${SSH[@]}" "docker exec -w /work/Fixer/src $NAME python3 -c 'import transformer_engine; from pix2pix_turbo_nocond_cosmos_base_faster_tokenizer import Pix2Pix_Turbo' 2>&1 | grep -v '^Megatron' | tail -3; exit \${PIPESTATUS[0]}" \
    || die "Fixer does not import in the container (see above)"
  echo "[fixer] installed on $HOST:~/$DIR"
}

cmd_run() {
  local in="${1:-}" out="${2:-}"
  [[ -d "$in" && -n "$out" ]] || die "usage: fixer.sh run IN_DIR OUT_DIR" 2
  cmd_status >/dev/null || exit 3
  container_up || die "could not start the container on $HOST"
  local run="runs/$(date -u +%Y%m%dT%H%M%SZ)-$$"
  mkdir -p "$out"
  "${SSH[@]}" "mkdir -p $DIR/$run" || die "could not make $HOST:$DIR/$run"
  rsync -a -e "ssh -o BatchMode=yes" "$in"/ "$HOST:$DIR/$run/in/" || die "could not send the views to $HOST"
  local rc=0
  "${SSH[@]}" "docker exec -w /work/Fixer $NAME python3 src/inference_pretrained_model.py --model $MODEL \
      --input /work/$run/in --output /work/$run/out --timestep 250 --warmup-iters 2 2>&1 | tr '\r' '\n' | grep -v '^\$' | tail -3; exit \${PIPESTATUS[0]}" || rc=1
  (( rc == 0 )) && { rsync -a -e "ssh -o BatchMode=yes" "$HOST:$DIR/$run/out/" "$out"/ || rc=1; }
  # The container writes as root: remove the run from inside it.
  "${SSH[@]}" "docker exec $NAME rm -rf /work/$run" || true
  (( rc == 0 )) || die "fixer failed on $HOST"
  echo "[fixer] $(find "$out" -maxdepth 1 -name '*.png' | wc -l) views fixed on $HOST"
}

case "${1:-}" in
  install) cmd_install;;
  run)     shift; cmd_run "$@";;
  status)  cmd_status;;
  *)       die "usage: fixer.sh install | run IN_DIR OUT_DIR | status" 2;;
esac
