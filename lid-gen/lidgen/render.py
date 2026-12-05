"""Quick matplotlib previews (no GPU / display needed)."""
from __future__ import annotations

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.colors as mc
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

LIGHT = np.array([0.3, -0.5, 0.8]) / np.linalg.norm([0.3, -0.5, 0.8])


def _tess(shape, tol=0.08):
    v, t = shape.tessellate(tol, 0.2)
    return np.array([(p.x, p.y, p.z) for p in v]), np.array(t)


def _draw(ax, parts, center, radius, el, az):
    for shape, col in parts:
        v, t = _tess(shape)
        tri = v[t]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
        shade = 0.35 + 0.65 * np.abs(n @ LIGHT)
        pc = Poly3DCollection(tri, edgecolor="none")
        pc.set_facecolor(np.clip(np.array(mc.to_rgb(col))[None] * shade[:, None], 0, 1))
        ax.add_collection3d(pc)
    for i, setlim in enumerate((ax.set_xlim, ax.set_ylim, ax.set_zlim)):
        setlim(center[i] - radius, center[i] + radius)
    ax.view_init(el, az)
    ax.set_box_aspect((1, 1, 1))
    ax.set_axis_off()


def preview(panels, out_path, title=""):
    """panels: list of (subtitle, [(shape, color), ...], (elev, azim))."""
    allv = np.vstack([_tess(s)[0] for _, parts, _ in panels for s, _ in parts])
    center = (allv.max(0) + allv.min(0)) / 2
    radius = (allv.max(0) - allv.min(0)).max() / 2 * 0.85
    fig = plt.figure(figsize=(3.6 * len(panels), 3.8))
    for i, (sub, parts, (el, az)) in enumerate(panels):
        ax = fig.add_subplot(1, len(panels), i + 1, projection="3d")
        _draw(ax, parts, center, radius, el, az)
        ax.set_title(sub, fontsize=10)
    fig.suptitle(title, fontsize=12)
    fig.tight_layout()
    fig.savefig(out_path, dpi=90)
    plt.close(fig)


def contact_sheet(pngs, out_path, cols=2):
    """Tile preview images into one overview image."""
    from PIL import Image

    ims = [Image.open(p) for p in pngs]
    if not ims:
        return
    w, h = ims[0].size
    rows = (len(ims) + cols - 1) // cols
    sheet = Image.new("RGB", (w * cols, h * rows), "white")
    for i, im in enumerate(ims):
        sheet.paste(im, ((i % cols) * w, (i // cols) * h))
    sheet.save(out_path)
