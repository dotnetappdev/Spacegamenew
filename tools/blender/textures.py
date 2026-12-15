"""Procedural texture painting with NumPy (row 0 = bottom of the part, u = around the circumference)."""
import numpy as np

rng = np.random.default_rng(7)


def value_noise(h, w, cells_y, cells_x, seed=0):
    r = np.random.default_rng(seed)
    g = r.random((cells_y + 2, cells_x + 2))
    ys = np.linspace(0, cells_y, h, endpoint=False)
    xs = np.linspace(0, cells_x, w, endpoint=False)
    y0 = ys.astype(int); x0 = xs.astype(int)
    fy = (ys - y0)[:, None]; fx = (xs - x0)[None, :]
    fy = fy * fy * (3 - 2 * fy); fx = fx * fx * (3 - 2 * fx)
    a = g[y0][:, x0]; b = g[y0][:, x0 + 1]; c = g[y0 + 1][:, x0]; d = g[y0 + 1][:, x0 + 1]
    return a * (1 - fx) * (1 - fy) + b * fx * (1 - fy) + c * (1 - fx) * fy + d * fx * fy


def fbm(h, w, base_y, base_x, octaves=4, seed=0):
    out = np.zeros((h, w)); amp = 1.0; tot = 0
    for o in range(octaves):
        out += amp * value_noise(h, w, base_y * 2 ** o, base_x * 2 ** o, seed + o)
        tot += amp; amp *= 0.5
    return out / tot


def rgb(h, w, c):
    img = np.zeros((h, w, 3)); img[:] = c
    return img


def hline(img, v, width_px, color, alpha=1.0):
    h = img.shape[0]
    y = int(v * h)
    y0, y1 = max(0, y - width_px // 2), min(h, y + max(1, width_px // 2 + width_px % 2))
    img[y0:y1] = img[y0:y1] * (1 - alpha) + np.array(color) * alpha


def vline(img, u, width_px, color, alpha=1.0, v0=0.0, v1=1.0):
    h, w = img.shape[:2]
    x = int(u * w) % w
    ya, yb = int(v0 * h), int(v1 * h)
    for k in range(-(width_px // 2), width_px - width_px // 2):
        img[ya:yb, (x + k) % w] = img[ya:yb, (x + k) % w] * (1 - alpha) + np.array(color) * alpha


def save(img, path):
    """Write a linear-RGB float image (row 0 = bottom) as an sRGB PNG using Blender's image API."""
    import bpy
    h, w = img.shape[:2]
    a = np.clip(img, 0, 1) ** (1 / 2.2)
    rgba = np.concatenate([a, np.ones((h, w, 1))], axis=2).astype(np.float32)
    im = bpy.data.images.new('tmp_paint', w, h, alpha=False)
    im.pixels.foreach_set(rgba.ravel())        # Blender rows start at the bottom too
    im.filepath_raw = path
    im.file_format = 'PNG'
    im.save()
    bpy.data.images.remove(im)
