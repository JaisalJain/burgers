"""Procedural PNG textures for the lab scene (labels, signs, pegboard), generated with PIL.

Files are written to ``sim/assets/textures/`` only when their pixels change, so scene
generation stays idempotent and the PNGs can be committed.
"""
from __future__ import annotations

import io
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

from burgers.paths import ASSETS_DIR

TEX_DIR: Path = ASSETS_DIR / "textures"


def _font(size: int) -> ImageFont.ImageFont:
    for name in ("DejaVuSans-Bold.ttf", "Arial Bold.ttf", "LiberationSans-Bold.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default(size=size)


def _save(img: Image.Image, name: str) -> Path:
    TEX_DIR.mkdir(parents=True, exist_ok=True)
    path = TEX_DIR / f"{name}.png"
    buf = io.BytesIO()
    img.save(buf, format="PNG", optimize=True)
    if not path.exists() or path.read_bytes() != buf.getvalue():
        path.write_bytes(buf.getvalue())
    return path


def _centered_text(draw: ImageDraw.ImageDraw, box: tuple[int, int, int, int], text: str,
                   fill: tuple[int, int, int], size: int, fill_frac: float = 0.9) -> None:
    """Draw centred (multi-line) text, shrinking the font until every line fits the box."""
    lines = text.split("\n")
    width = (box[2] - box[0]) * fill_frac
    height = (box[3] - box[1]) * fill_frac
    while True:
        f = _font(size)
        boxes = [draw.textbbox((0, 0), ln, font=f) for ln in lines]
        too_wide = max(b[2] - b[0] for b in boxes) > width
        too_tall = sum(b[3] for b in boxes) + 6 * (len(lines) - 1) > height
        if size <= 8 or not (too_wide or too_tall):
            break
        size -= 2
    heights = [draw.textbbox((0, 0), ln, font=f)[3] for ln in lines]
    y = box[1] + (box[3] - box[1] - sum(heights) - 6 * (len(lines) - 1)) // 2
    for ln, h in zip(lines, heights, strict=True):
        w = draw.textlength(ln, font=f)
        draw.text((box[0] + (box[2] - box[0] - w) / 2, y), ln, font=f, fill=fill)
        y += h + 6


def label(name: str, text: str, bg: tuple[int, int, int], fg: tuple[int, int, int] = (255, 255, 255),
          size: tuple[int, int] = (512, 192), font_px: int = 110, border: tuple[int, int, int] | None = None) -> Path:
    """Rectangular label with centred text."""
    img = Image.new("RGB", size, bg)
    d = ImageDraw.Draw(img)
    if border:
        d.rectangle([6, 6, size[0] - 7, size[1] - 7], outline=border, width=10)
    _centered_text(d, (0, 0, *size), text, fg, font_px)
    return _save(img, name)


def warning_sign(name: str, text: str) -> Path:
    """Yellow ISO-style warning sign: black triangle with '!' above a text band."""
    W, H = 384, 512
    img = Image.new("RGB", (W, H), (250, 204, 21))
    d = ImageDraw.Draw(img)
    d.rectangle([8, 8, W - 9, H - 9], outline=(20, 20, 20), width=8)
    tri = [(W / 2, 40), (W - 50, 290), (50, 290)]
    d.polygon(tri, fill=(20, 20, 20))
    d.polygon([(W / 2, 85), (W - 92, 266), (92, 266)], fill=(250, 204, 21))
    _centered_text(d, (0, 130, W, 260), "!", (20, 20, 20), 110)
    _centered_text(d, (20, 300, W - 20, H - 30), text, (20, 20, 20), 46)
    return _save(img, name)


def mandatory_sign(name: str, text: str) -> Path:
    """Blue ISO-style mandatory sign (circle) with a text band."""
    W, H = 384, 512
    img = Image.new("RGB", (W, H), (255, 255, 255))
    d = ImageDraw.Draw(img)
    d.rectangle([8, 8, W - 9, H - 9], outline=(0, 82, 160), width=8)
    d.ellipse([72, 36, W - 72, 276], fill=(0, 82, 160))
    # goggles pictogram
    d.rounded_rectangle([110, 130, 182, 180], radius=22, fill=(255, 255, 255))
    d.rounded_rectangle([202, 130, 274, 180], radius=22, fill=(255, 255, 255))
    d.rectangle([180, 145, 204, 160], fill=(255, 255, 255))
    _centered_text(d, (20, 296, W - 20, H - 30), text, (0, 82, 160), 46)
    return _save(img, name)


def pegboard(name: str = "pegboard") -> Path:
    """Off-white pegboard with a hole grid."""
    W = H = 512
    img = Image.new("RGB", (W, H), (226, 222, 210))
    d = ImageDraw.Draw(img)
    for x in range(16, W, 32):
        for y in range(16, H, 32):
            d.ellipse([x - 5, y - 5, x + 5, y + 5], fill=(120, 116, 106))
    return _save(img, name)


def make_all() -> dict[str, Path]:
    """Generate every texture used by :mod:`burgers.world.scene`; returns name -> path."""
    return {
        "lbl_pass": label("lbl_pass", "PASS", (22, 140, 60), border=(255, 255, 255)),
        "lbl_fail": label("lbl_fail", "FAIL", (200, 40, 40), border=(255, 255, 255)),
        "lbl_inspect": label("lbl_inspect", "INSPECT", (31, 111, 235), font_px=86),
        "lbl_tray": label("lbl_tray", "SPECIMENS IN", (237, 237, 234), fg=(46, 49, 53), size=(512, 96), font_px=56),
        "banner": label("banner", "METALLOGRAPHY LAB  |  SAMPLE PREP & INSPECTION", (46, 49, 53),
                        fg=(237, 237, 234), size=(1024, 96), font_px=46),
        "sign_robot": warning_sign("sign_robot", "CAUTION\nROBOT ARM\nIN MOTION"),
        "sign_eyes": mandatory_sign("sign_eyes", "EYE\nPROTECTION\nREQUIRED"),
        "pegboard": pegboard(),
        "cabinet_lbl": label("cabinet_lbl", "MOUNTS  A-F", (237, 237, 234), fg=(46, 49, 53),
                             size=(512, 128), font_px=72),
    }
