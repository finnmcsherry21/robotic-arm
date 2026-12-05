"""Side-by-side before/after renders: python tools/before_after.py <before_dir> -> ../docs/renders/before_after_*.png"""
import os, sys
from PIL import Image, ImageDraw, ImageFont
HERE = os.path.dirname(os.path.abspath(__file__)); R = os.path.join(HERE, "..", "..", "docs", "renders")
before = sys.argv[1]
for n in ("01_home_iso.png", "02_reach_horizontal_side.png", "06_back_spring.png"):
    a, b = Image.open(os.path.join(before, n)).convert("RGB"), Image.open(os.path.join(R, n)).convert("RGB")
    h = 600; a = a.resize((int(a.width * h / a.height), h)); b = b.resize((int(b.width * h / b.height), h))
    out = Image.new("RGB", (a.width + b.width + 10, h + 40), "white"); out.paste(a, (0, 40)); out.paste(b, (a.width + 10, 40))
    d = ImageDraw.Draw(out)
    try: f = ImageFont.truetype("DejaVuSans-Bold.ttf", 24)
    except Exception: f = None
    d.text((10, 8), "Before (CP5: belts + big cycloids)", fill="black", font=f); d.text((a.width + 20, 8), "After (CP6: inline 20:1 gearboxes, covers)", fill="black", font=f)
    out.save(os.path.join(R, "before_after_" + n), optimize=True)
    print("wrote before_after_" + n)
