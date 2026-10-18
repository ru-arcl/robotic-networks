"""Regenerate docs/media/demo.gif from real snapshots of the browser demo.

    python docs/media/make_gif.py [--chrome /usr/bin/google-chrome]

Each frame is a headless-Chrome screenshot of docs/index.html in its stage-only view at a
fraction of the plan's duration (``?s=4&n=200&r=0.09&seed=1&ui=stage&t=...``), so the GIF
shows exactly what the demo draws: Strategy 4, where cells match locally at t = 0, relays
carry the leftovers to the center and back, and the last robots drive to their targets.
Needs Google Chrome or Chromium and Pillow.
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

from PIL import Image, ImageChops

HERE = Path(__file__).resolve().parent
PAGE = (HERE.parent / "index.html").as_uri()
OUT = HERE / "demo.gif"
W, H = 672, 1000  # the window; frames are cropped to the content
VIEW = "s=4&n=200&r=0.09&seed=1&pick=first&ui=stage&theme=light"
FRAMES = 52  # t = 0, 1/51, ..., 1 of the plan's duration
HOLD = {0: 1500, FRAMES - 1: 2500}  # ms on the first and last frame; 90 ms otherwise


def shoot(chrome: str, url: str, path: str, attempts: int = 4) -> None:
    """One headless screenshot; ``--screenshot`` occasionally hangs, so retry with a fresh profile."""
    for k in range(attempts):
        with tempfile.TemporaryDirectory() as profile:
            try:
                subprocess.run([chrome, "--headless=new", "--disable-gpu", "--hide-scrollbars", "--no-first-run",
                                "--no-default-browser-check", "--force-device-scale-factor=1",
                                f"--user-data-dir={profile}", f"--window-size={W},{H}", f"--screenshot={path}", url],
                               check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=40)
                return
            except subprocess.TimeoutExpired:
                if k == attempts - 1:
                    raise


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--chrome", default=shutil.which("google-chrome") or shutil.which("chromium") or "chromium")
    args = ap.parse_args()
    frames = []
    with tempfile.TemporaryDirectory() as tmp:
        for i in range(FRAMES):
            path = os.path.join(tmp, f"{i:03d}.png")
            shoot(args.chrome, f"{PAGE}?{VIEW}&t={i / (FRAMES - 1):.4f}", path)
            frames.append(Image.open(path).convert("RGB"))
    # crop every frame to the union of the content (the page background is uniform)
    bg = Image.new("RGB", frames[0].size, frames[0].getpixel((W - 2, H - 2)))
    box = None
    for f in frames:
        b = ImageChops.difference(f, bg).getbbox()
        box = b if box is None else (min(box[0], b[0]), min(box[1], b[1]), max(box[2], b[2]), max(box[3], b[3]))
    box = (max(0, box[0] - 10), max(0, box[1] - 10), min(W, box[2] + 10), min(H, box[3] + 10))
    frames = [f.crop(box) for f in frames]
    # one palette for all frames, taken from frames that show every robot state
    picks = [frames[k] for k in (0, FRAMES // 3, FRAMES // 2, FRAMES - 1)]
    sheet = Image.new("RGB", (picks[0].width, picks[0].height * len(picks)))
    for k, f in enumerate(picks):
        sheet.paste(f, (0, k * f.height))
    pal = sheet.quantize(colors=96, method=Image.Quantize.MEDIANCUT)
    gif = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
    durations = [HOLD.get(i, 90) for i in range(FRAMES)]
    gif[0].save(OUT, save_all=True, append_images=gif[1:], duration=durations, loop=0, optimize=True)
    print(f"wrote {OUT.relative_to(HERE.parent.parent)}: {len(gif)} frames, {gif[0].width} x {gif[0].height}, "
          f"{OUT.stat().st_size // 1024} KiB")


if __name__ == "__main__":
    main()
