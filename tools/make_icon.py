"""앱 아이콘(.ico/.png)을 그려요 — web/icon.svg와 같은 로봇개 얼굴. .exe 빌드(GitHub Actions)에서 한 번 실행해요.
사용: python tools/make_icon.py   → build/icon.ico, build/icon.png"""
import os

from PIL import Image, ImageDraw

S = 1024   # 크게 그린 뒤 줄여서 부드럽게
k = S / 512


def draw():
    im = Image.new("RGBA", (S, S), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    P = lambda *a: [v * k for v in a]
    d.rounded_rectangle(P(0, 0, 512, 512), radius=112 * k, fill="#0e1116")
    d.polygon(P(112, 168, 150, 74, 222, 150), fill="#4c8dff")
    d.polygon(P(400, 168, 362, 74, 290, 150), fill="#4c8dff")
    d.rounded_rectangle(P(104, 132, 408, 382), radius=84 * k, fill="#1d2430", outline="#4c8dff", width=int(14 * k))
    for cx in (198, 314):
        d.ellipse(P(cx - 24, 208, cx + 24, 256), fill="#39d98a")
    d.ellipse(P(192, 280, 320, 364), fill="#161b24", outline="#4c8dff", width=int(8 * k))
    d.ellipse(P(237, 293, 275, 319), fill="#e6ebf2")
    return im


if __name__ == "__main__":
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build")
    os.makedirs(out, exist_ok=True)
    im = draw()
    im.resize((512, 512), Image.LANCZOS).save(os.path.join(out, "icon.png"))
    im.save(os.path.join(out, "icon.ico"), sizes=[(256, 256), (128, 128), (64, 64), (48, 48), (32, 32), (16, 16)])
    print("아이콘 저장:", os.path.abspath(out))
