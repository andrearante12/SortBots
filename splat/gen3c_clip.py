#!/usr/bin/env python3
"""Paint one clip with GEN3C. Runs on the generator host, inside its container
(scripts/gen3c.sh copies this file there and runs it from the GEN3C checkout); nothing
else in the repo is needed beside it.

    gen3c_clip.py CLIP_DIR [--steps 35] [--seed 1]

CLIP_DIR/cond/NNN.png   what is known of the scene in frame NNN (splat/fill.py renders it);
                        000 is a real photo, the frame the video starts on
CLIP_DIR/mask/NNN.png   white where that is known
-> CLIP_DIR/frames/NNN.png, the same size and count.

The model takes exactly 121 frames of 1280x704. No text prompt: the T5 encoder is another
45 GB of memory and download, and with a first frame and a rendered condition for every
later one there is nothing left for words to say (disable_prompt_encoder). No guardrail
models and no prompt upsampler either: neither runs without a prompt.
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np
import torch
from PIL import Image

W, H, FRAMES = 1280, 704, 121


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("clip", type=Path)
    ap.add_argument("--steps", type=int, default=35)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    dev = torch.device("cuda")

    def stack(sub, mode):
        files = sorted((a.clip / sub).glob("*.png"))
        if len(files) != FRAMES:
            sys.exit(f"{a.clip / sub}: {len(files)} frames, the model takes {FRAMES}")
        arr = np.stack([np.asarray(Image.open(f).convert(mode)) for f in files])
        if arr.shape[1:3] != (H, W):
            sys.exit(f"{a.clip / sub}: {arr.shape[2]}x{arr.shape[1]}, the model takes {W}x{H}")
        return torch.from_numpy(arr).to(dev)
    warps, masks = stack("cond", "RGB"), stack("mask", "L") > 127
    masks[0] = True
    cond = (warps.float() / 127.5 - 1).permute(0, 3, 1, 2)
    cond = (cond + 1) * masks[:, None].float() - 1      # unknown is -1, as GEN3C's own cache has it
    seed = cond[0].clone()

    from cosmos_predict1.diffusion.inference.gen3c_pipeline import Gen3cPipeline
    from cosmos_predict1.utils import misc
    torch.enable_grad(False)
    misc.set_random_seed(a.seed)
    pipe = Gen3cPipeline(inference_type="video2world", checkpoint_dir="checkpoints", checkpoint_name="Gen3C-Cosmos-7B",
                         prompt_upsampler_dir="Pixtral-12B", enable_prompt_upsampler=False, offload_network=False,
                         offload_tokenizer=False, offload_text_encoder_model=False, offload_prompt_upsampler=True,
                         offload_guardrail_models=True, disable_guardrail=True, disable_prompt_encoder=True,
                         guidance=1, num_steps=a.steps, height=H, width=W, fps=24, num_video_frames=FRAMES, seed=a.seed)
    t0 = time.time()
    video, _ = pipe.generate(prompt="", image_path=seed[None, :, None], negative_prompt=None,
                             rendered_warp_images=cond[None, :, None],
                             rendered_warp_masks=masks[None, :, None, None].float())
    out = a.clip / "frames"
    out.mkdir(exist_ok=True)
    for i, fr in enumerate(video):
        Image.fromarray(fr).save(out / f"{i:03d}.png")
    print(f"painted {len(video)} frames in {time.time() - t0:.0f} s", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
