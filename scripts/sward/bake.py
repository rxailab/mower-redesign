# Bake the Sward site images (sward-site/assets/img) from the slate-blue renders and the garden photos.
# usage: python bake.py RENDERS_DIR OUT_DIR
#   RENDERS_DIR: render_r1.py outputs (PALETTE=slate RING_E=3) s_<view>.png and d_dockhero.png, see README.md
#   garden photos: src/garden_refs.jpg, the user's 2 x 2 sheet of concept photos (each panel about 600 x 400)
import sys, os
import numpy as np
from PIL import Image, ImageFilter

R, O = sys.argv[1:3]; os.makedirs(O, exist_ok=True)
SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'src')
r = lambda v: os.path.join(R, f's_{v}.png')


def save(im, name, q=82):
    p = os.path.join(O, name)
    if name.endswith('.jpg'): im.convert('RGB').save(p, 'JPEG', quality=q, optimize=True, progressive=True)
    else: im.save(p, 'WEBP', quality=q, method=6)
    print(name, im.size, round(os.path.getsize(p) / 1024), 'kB')


def bbox(a, thr):
    ys, xs = np.nonzero(np.asarray(a)[..., 3] > thr); return xs.min(), xs.max(), ys.min(), ys.max()


def cutout(src, w, h, pad=0.06, fade=0.1, thr=10, rot=0, noshadow=False):
    """Transparent render -> crop of aspect w:h round the mower (alpha > thr) and its shadow, edges faded out.
    noshadow: drop the shadow-catcher pixels (partial alpha) and keep only the mower itself."""
    a = Image.open(src).convert('RGBA')
    if noshadow:
        arr = np.asarray(a).copy(); al = arr[..., 3].astype(np.float32); arr[..., 3] = (np.clip((al - 170) / 85, 0, 1) * 255).astype(np.uint8); a = Image.fromarray(arr, 'RGBA')
    else:      # the catcher leaves a faint, wide ambient shadow that reads as a box on the page: lift its floor, keep the contact shadow
        arr = np.asarray(a).copy(); al = arr[..., 3].astype(np.float32); arr[..., 3] = (np.clip((al - 18) / (255 - 18), 0, 1) * 255).astype(np.uint8); a = Image.fromarray(arr, 'RGBA')
    if rot: a = a.rotate(rot, expand=True)
    x0, x1, y0, y1 = bbox(a, thr)
    cw, ch = (x1 - x0) * (1 + 2 * pad), (y1 - y0) * (1 + 2 * pad); rr = w / h
    if cw / ch < rr: cw = ch * rr
    else: ch = cw / rr
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    box = (int(cx - cw / 2), int(cy - ch / 2), int(cx + cw / 2), int(cy + ch / 2))
    c = a.crop(box).resize((w, h), Image.LANCZOS)
    if fade:
        yy, xx = np.mgrid[0:h, 0:w]; e = np.minimum.reduce([xx / (fade * w), (w - 1 - xx) / (fade * w), yy / (fade * h), (h - 1 - yy) / (fade * h)])
        f = np.clip(e, 0, 1); f = f * f * (3 - 2 * f); arr = np.asarray(c).copy(); arr[..., 3] = (arr[..., 3] * f).astype(np.uint8); c = Image.fromarray(arr, 'RGBA')
    return c, box


def backdrop(w, h, c0, c1, cx=0.5, cy=0.42):
    yy, xx = np.mgrid[0:h, 0:w]; d = np.hypot((xx - w * cx) / w, (yy - h * cy) / h)
    bg = np.array(c0, float) + (np.array(c1, float) - np.array(c0, float)) * np.clip(d / 0.75, 0, 1)[..., None]
    return Image.fromarray(bg.astype(np.uint8)).convert('RGBA')


LIGHT = ((240, 242, 245), (214, 219, 226)); DARK = ((44, 49, 57), (18, 20, 24))


def on(bg, layer, x=0, y=0):
    b = bg.copy(); b.alpha_composite(layer, (x, y)); return b.convert('RGB')


def cover(src, w, h, fx=0.5, fy=0.5):
    """Whole render (transparent) scaled to cover w x h, focus point (fx, fy)."""
    a = Image.open(src).convert('RGBA'); s = max(w / a.width, h / a.height); a = a.resize((round(a.width * s), round(a.height * s)), Image.LANCZOS)
    x = int(np.clip(fx * a.width - w / 2, 0, a.width - w)); y = int(np.clip(fy * a.height - h / 2, 0, a.height - h)); return a.crop((x, y, x + w, y + h))


# hero: head-on, the name behind it; transparent so the page gradient shows through
hm, _ = cutout(r('headon'), 1800, 1012, 0.10, 0.1, thr=250)      # framed on the body itself (not the shadow), so the CSS can place it
save(hm, 'hero-mower.webp', 86); save(hm.resize((900, 506), Image.LANCZOS), 'hero-mower-900.webp', 84)
# intro: two floating views
save(cutout(r('low34'), 1400, 934, 0.05)[0], 'intro-34.webp', 84)
save(cutout(r('topdown'), 1000, 1000, 0.14, 0.3, rot=180)[0], 'intro-top.webp', 84)
# garden photos (crop each panel of the 2 x 2 sheet, x2 with a light sharpen)
G = Image.open(os.path.join(SRC, 'garden_refs.jpg')).convert('RGB')
for nm, box in (('front', (16, 16, 615, 415)), ('side', (632, 16, 1231, 415)), ('rear', (16, 472, 615, 871)), ('top', (632, 472, 1231, 871))):
    save(G.crop(box).resize((1200, 800), Image.LANCZOS).filter(ImageFilter.UnsharpMask(1.2, 50, 2)), f'life-{nm}.webp', 84)
# wheel light on dark
save(on(backdrop(1400, 1400, *DARK, cx=0.55, cy=0.45), cover(r('wheel3'), 1400, 1400, 0.58, 0.55)), 'wheel-dark.webp', 84)
# dark band: the mower right of centre on a dark studio sweep, room on the left for the text
c, _ = cutout(r('hero'), 1300, 867, 0.04, 0.12)
save(on(backdrop(2000, 1125, *DARK, cx=0.66, cy=0.4), c, 640, 110), 'dark-front.webp', 82)
# closer look panels
for nm, v in (('colour', 'hero'), ('sensor', 'sensor2'), ('wheel', 'wheel3'), ('panel', 'panel2'), ('stop', 'stopr'), ('rear', 'rear34')):
    save(on(backdrop(1600, 1067, *LIGHT), cover(r(v), 1600, 1067)), f'c-{nm}.webp')
save(on(backdrop(1600, 1067, *LIGHT), cover(os.path.join(R, 'd_dockhero.png'), 1600, 1067)), 'c-dock.webp')
c, _ = cutout(r('front'), 900, 1200, 0.06, 0.1)
save(on(backdrop(900, 1200, *LIGHT), c), 'c-front.webp')
# specs: side view, tight on the body (alpha > 250) so the dimension lines line up; print where the body sits
pad = 0.04; c, box = cutout(r('sidelow'), 1600, 700, pad, 0, thr=250, noshadow=True)
a = Image.open(r('sidelow')).convert('RGBA'); x0, x1, y0, y1 = bbox(a, 250); bw, bh = box[2] - box[0], box[3] - box[1]
print('spec body: left %.1f%% right %.1f%% top %.1f%% bottom %.1f%%' % (100 * (x0 - box[0]) / bw, 100 * (box[2] - x1) / bw, 100 * (y0 - box[1]) / bh, 100 * (box[3] - y1) / bh))
save(c, 'spec-side.webp', 84)
# waitlist: on the dock
save(cutout(os.path.join(R, 'd_dockhero.png'), 1600, 900, 0.12, 0.2)[0], 'wl-dock.webp', 84)
# share image
c, _ = cutout(r('hero'), 1000, 630, 0.04, 0.1)
save(on(backdrop(1200, 630, *LIGHT), c, 100, 0), 'og.jpg', 84)
