from pathlib import Path

from PIL import Image, ImageDraw

S, K = 512, 4
W = S * K
img = Image.new("RGBA", (W, W), (0, 0, 0, 0))
d = ImageDraw.Draw(img)
s = lambda *v: [x * K for x in v]  # noqa: E731
d.rounded_rectangle(s(16, 16, 496, 496), radius=96 * K, fill=(20, 23, 28, 255))
yellow, shade, orange = (250, 204, 60, 255), (226, 170, 40, 255), (245, 128, 40, 255)
d.ellipse(s(96, 270, 436, 470), fill=shade)
d.ellipse(s(150, 90, 370, 310), fill=yellow)
d.rectangle(s(205, 260, 330, 330), fill=yellow)
d.ellipse(s(110, 290, 430, 450), fill=yellow)
d.polygon(s(330, 175, 445, 205, 440, 225, 330, 240), fill=orange)
d.polygon(s(330, 230, 430, 228, 330, 262), fill=(214, 100, 30, 255))
d.ellipse(s(278, 150, 316, 188), fill=(20, 23, 28, 255))
d.ellipse(s(296, 158, 308, 170), fill=(255, 255, 255, 255))
d.chord(s(150, 320, 330, 430), 200, 340, fill=shade)
img.resize((S, S), Image.LANCZOS).save(Path(__file__).with_name("icon.png"))
