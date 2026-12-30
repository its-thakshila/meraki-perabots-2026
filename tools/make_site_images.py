"""Make light web copies of the website's photos (docs/images/web/*.webp).

    python tools/make_site_images.py

The originals stay in docs/images (full quality, used for the README and downloads); the page
loads these WebP copies instead, which are several times smaller. The hero photo is written in
three widths so phones download a small one."""
import os

from PIL import Image, ImageOps

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "docs", "images")
OUT = os.path.join(SRC, "web")

HERO = "IMG_1140.JPG"
HERO_WIDTHS = (640, 1100, 1600)
PHOTOS = ("IMG_1088.JPG", "IMG_1096.JPG", "IMG_1097.JPG", "IMG_1101.JPG", "IMG_1102.JPG", "IMG_1103.JPG",
          "IMG_1108.JPG", "IMG_1120.JPG", "IMG_1139.JPG", "robot-closeup.jpg", "testing-start.JPG")
MAX_W = 1200


def save(im, name, width):
    if im.width > width:
        im = im.resize((width, round(im.height * width / im.width)), Image.LANCZOS)
    path = os.path.join(OUT, name)
    im.save(path, "WEBP", quality=80, method=6)
    print(f"{name:28s} {im.width}x{im.height}  {os.path.getsize(path) // 1024} KB")


def main():
    os.makedirs(OUT, exist_ok=True)
    hero = ImageOps.exif_transpose(Image.open(os.path.join(SRC, HERO))).convert("RGB")
    stem = os.path.splitext(HERO)[0].lower()
    for w in HERO_WIDTHS:
        save(hero, f"{stem}-{w}.webp", w)
    for f in PHOTOS:
        im = ImageOps.exif_transpose(Image.open(os.path.join(SRC, f))).convert("RGB")
        save(im, os.path.splitext(f)[0].lower() + ".webp", MAX_W)


if __name__ == "__main__":
    main()
