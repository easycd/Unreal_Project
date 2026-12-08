"""생성한 메시를 간단히 그려서 형태를 확인한다 (작업용)."""
import sys
import numpy as np
from PIL import Image

COL = {'M_RobotPaint': (232, 228, 215), 'M_RobotDark': (45, 47, 52), 'M_Steel': (150, 155, 160), 'M_Rubber': (25, 25, 25),
       'M_RobotAccent': (30, 80, 170), 'M_Copper': (190, 120, 60), 'M_Aluminum': (190, 195, 200), 'M_HoseBlue': (40, 90, 200),
       'M_GunBody': (200, 60, 40), 'M_SafetyYellow': (240, 190, 20),
       'M_BodySteel': (185, 190, 196), 'M_BodyAlu': (205, 208, 212), 'M_BodySteelDark': (120, 126, 134)}


def render(asm, path, az=35, el=20, size=900):
    V, F, C = [], [], []
    off = 0
    for m, k in asm.items:
        V.append(m.vertices); F.append(m.faces + off); off += len(m.vertices)
        C += [COL.get(k, (170, 170, 170))] * len(m.faces)
    V = np.vstack(V); F = np.vstack(F); C = np.array(C, float)
    a, e = np.radians(az), np.radians(el)
    fwd = np.array([-np.cos(e) * np.cos(a), -np.cos(e) * np.sin(a), -np.sin(e)])
    right = np.cross(fwd, [0, 0, 1]); right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    P = np.c_[V @ right, V @ up, V @ fwd]
    lo, hi = P[:, :2].min(0), P[:, :2].max(0)
    sc = (size - 40) / (hi - lo).max()
    xy = (P[:, :2] - lo) * sc + 20
    xy[:, 1] = size - xy[:, 1]
    tri = xy[F]; z = P[:, 2][F]
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-9)[:, None]
    L = up * 0.55 + right * 0.35 - fwd * 0.75; L /= np.linalg.norm(L)
    sh = 0.3 + 0.7 * np.clip(n @ L, 0, 1)
    img = np.full((size, size, 3), 245, np.uint8); zb = np.full((size, size), 1e9)
    for i in np.where(n @ fwd < 0)[0]:
        t = tri[i]
        x0, y0 = np.floor(t.min(0)).astype(int); x1, y1 = np.ceil(t.max(0)).astype(int)
        x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, size - 1), min(y1, size - 1)
        if x1 < x0 or y1 < y0: continue
        gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + .5, np.arange(y0, y1 + 1) + .5)
        d = (t[1, 1] - t[2, 1]) * (t[0, 0] - t[2, 0]) + (t[2, 0] - t[1, 0]) * (t[0, 1] - t[2, 1])
        if abs(d) < 1e-9: continue
        w0 = ((t[1, 1] - t[2, 1]) * (gx - t[2, 0]) + (t[2, 0] - t[1, 0]) * (gy - t[2, 1])) / d
        w1 = ((t[2, 1] - t[0, 1]) * (gx - t[2, 0]) + (t[0, 0] - t[2, 0]) * (gy - t[2, 1])) / d
        w2 = 1 - w0 - w1
        zz = w0 * z[i, 0] + w1 * z[i, 1] + w2 * z[i, 2]
        sub = zb[y0:y1 + 1, x0:x1 + 1]
        mk = (w0 >= 0) & (w1 >= 0) & (w2 >= 0) & (zz < sub)
        sub[mk] = zz[mk]
        img[y0:y1 + 1, x0:x1 + 1][mk] = (C[i] * sh[i]).astype(np.uint8)
    Image.fromarray(img).save(path)


def sheet(items, path, cols=3, size=420, **kw):
    """여러 메시를 한 장에 모아 그린다."""
    import math, tempfile, os
    rows = math.ceil(len(items) / cols)
    out = Image.new('RGB', (cols * size, rows * size), (245, 245, 245))
    for i, a in enumerate(items):
        p = os.path.join(tempfile.gettempdir(), '_cell.png')
        render(a, p, size=size, **kw)
        out.paste(Image.open(p), ((i % cols) * size, (i // cols) * size))
    out.save(path)
