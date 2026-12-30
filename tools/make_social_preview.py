"""Make the 1280 x 640 social preview image (docs/images/social-preview.png).

    python tools/make_social_preview.py

Used as the GitHub repository's social preview and as the website's link-preview image:
the team photo on the right, fading into the navy background, with the title on the left.
Fonts: Segoe UI from Windows (falls back to PIL's default font elsewhere)."""
import os

from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "docs", "images", "IMG_1140.JPG")
OUT = os.path.join(ROOT, "docs", "images", "social-preview.png")
W, H = 1280, 640
NAVY_DARK, NAVY = (14, 18, 42), (27, 35, 80)
GOLD, INK, MUTED = (227, 181, 90), (255, 255, 255), (196, 201, 224)


def font(name, size):
    for p in (os.path.join(os.environ.get("WINDIR", "C:/Windows"), "Fonts", name), name):
        try:
            return ImageFont.truetype(p, size)
        except OSError:
            pass
    return ImageFont.load_default()


def main():
    # background: soft navy gradient, left to right
    bg = Image.new("RGB", (W, H))
    px = bg.load()
    for x in range(W):
        t = x / (W - 1)
        c = tuple(round(a + (b - a) * t) for a, b in zip(NAVY_DARK, NAVY))
        for y in range(H):
            px[x, y] = c

    # photo: the five of us with the award, without the watermark strip, fading in from the left
    photo = Image.open(SRC).convert("RGB").crop((380, 100, 1780, 1240))
    photo = photo.resize((round(photo.width * H / photo.height), H), Image.LANCZOS)
    x0 = W - photo.width
    mask = Image.new("L", photo.size)
    mp = mask.load()
    fade = 150
    for x in range(photo.width):
        a = min(1.0, x / fade)
        a = a * a * (3 - 2 * a)                                    # smoothstep
        for y in range(photo.height):
            b = min(1.0, (photo.height - y) / 70)                  # soft bottom edge
            mp[x, y] = round(255 * a * b)
    bg.paste(photo, (x0, 0), mask)

    d = ImageDraw.Draw(bg)
    left = 64
    # gold badge
    f_badge = font("segoeuib.ttf", 19)
    label = "CHAMPIONS  ·  PERABOTS 2026"
    tw = d.textlength(label, font=f_badge)
    d.rounded_rectangle((left, 150, left + tw + 36, 150 + 40), radius=20, fill=GOLD)
    d.text((left + 18, 170), label, font=f_badge, fill=(26, 20, 5), anchor="lm")
    # title
    d.text((left - 3, 214), "Team Meraki", font=font("segoeuib.ttf", 66), fill=INK)
    # subtitle
    f_sub = font("segoeui.ttf", 27)
    for i, line in enumerate(("A low-cost autonomous robot", "that maps, explores and makes", "the winning move.")):
        d.text((left, 318 + i * 38), line, font=f_sub, fill=(230, 232, 245))
    # footer line
    d.line((left, 470, left + 56, 470), fill=GOLD, width=3)
    d.text((left, 488), "ESP32  ·  Digital twin  ·  SIL / HIL testing", font=font("segoeui.ttf", 20), fill=MUTED)
    d.text((left, 520), "its-thakshila.github.io/meraki-perabots-2026", font=font("segoeuib.ttf", 20), fill=GOLD)

    bg.save(OUT, optimize=True)
    print("wrote", os.path.relpath(OUT, ROOT), bg.size)


if __name__ == "__main__":
    main()
