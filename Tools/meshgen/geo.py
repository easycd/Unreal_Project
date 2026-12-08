"""메시 생성 공용 함수. 단위 cm, Z-up, 좌표는 언리얼 기준으로 작성한다."""
import math
import os

import numpy as np
import trimesh
from shapely.geometry import Polygon
from trimesh.transformations import rotation_matrix, translation_matrix

X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)


class Asm:
    """재질 이름이 붙은 메시 묶음."""

    def __init__(self):
        self.items = []

    def add(self, mesh, mat):
        if isinstance(mesh, Asm):
            self.items += [(m.copy(), k) for m, k in mesh.items]
        else:
            self.items.append((mesh, mat))
        return self

    def merge(self, other, T=None):
        for m, k in other.items:
            m = m.copy()
            if T is not None:
                m.apply_transform(T)
            self.items.append((m, k))
        return self

    def xf(self, T):
        for m, _ in self.items:
            m.apply_transform(T)
        return self

    def copy(self):
        a = Asm()
        a.items = [(m.copy(), k) for m, k in self.items]
        return a

    def tris(self):
        return sum(len(m.faces) for m, _ in self.items)

    def bounds(self):
        b = np.array([m.bounds for m, _ in self.items])
        return b[:, 0].min(0), b[:, 1].max(0)


def T(x=0, y=0, z=0):
    return translation_matrix([x, y, z])


def R(deg, axis, point=None):
    return rotation_matrix(math.radians(deg), axis, point)


def mv(m, x=0, y=0, z=0):
    m.apply_translation([x, y, z])
    return m


def rot(m, deg, axis, point=None):
    m.apply_transform(R(deg, axis, point))
    return m


def box(sx, sy, sz, bevel=0.0, at=(0, 0, 0)):
    """중심 기준 박스. bevel > 0 이면 모서리를 깎는다."""
    if bevel <= 0:
        m = trimesh.creation.box(extents=[sx, sy, sz])
    else:
        b = min(bevel, sx / 2.01, sy / 2.01, sz / 2.01)
        hx, hy, hz = sx / 2, sy / 2, sz / 2
        pts = []
        for i in (-1, 1):
            for j in (-1, 1):
                for k in (-1, 1):
                    pts.append((i * (hx - b), j * (hy - b), k * hz))
                    pts.append((i * (hx - b), j * hy, k * (hz - b)))
                    pts.append((i * hx, j * (hy - b), k * (hz - b)))
        m = trimesh.convex.convex_hull(np.array(pts))
    m.apply_translation(at)
    return m


def box0(sx, sy, sz, bevel=0.0, at=(0, 0, 0)):
    """바닥면 중심 기준 박스."""
    return box(sx, sy, sz, bevel, (at[0], at[1], at[2] + sz / 2))


def lathe(profile, sections=32, axis='z'):
    """(r, h) 단면을 축 둘레로 회전."""
    pr = np.array(profile, dtype=float)
    m = trimesh.creation.revolve(pr, sections=sections)
    if axis == 'x':
        m.apply_transform(R(90, Y))
    elif axis == 'y':
        m.apply_transform(R(-90, X))
    return m


def cyl(r, h, sections=32, axis='z', bevel=0.0, center=False, at=(0, 0, 0)):
    """원기둥. 기본은 바닥면 중심 기준, bevel 로 모서리 처리."""
    b = min(bevel, r * 0.49, h * 0.49)
    if b > 0:
        prof = [(0, 0), (r - b, 0), (r, b), (r, h - b), (r - b, h), (0, h)]
    else:
        prof = [(0, 0), (r, 0), (r, h), (0, h)]
    m = lathe(prof, sections)
    if center:
        m.apply_translation([0, 0, -h / 2])
    if axis == 'x':
        m.apply_transform(R(90, Y))
    elif axis == 'y':
        m.apply_transform(R(-90, X))
    m.apply_translation(at)
    return m


def ring(r_out, r_in, h, sections=32, axis='z', center=False, at=(0, 0, 0)):
    m = lathe([(r_in, 0), (r_out, 0), (r_out, h), (r_in, h), (r_in, 0)], sections)
    if center:
        m.apply_translation([0, 0, -h / 2])
    if axis == 'x':
        m.apply_transform(R(90, Y))
    elif axis == 'y':
        m.apply_transform(R(-90, X))
    m.apply_translation(at)
    return m


def sphere(r, sub=2, at=(0, 0, 0)):
    m = trimesh.creation.icosphere(subdivisions=sub, radius=r)
    m.apply_translation(at)
    return m


def hull(*meshes):
    """여러 형상을 감싸는 볼록 껍질. 주물 하우징 같은 덩어리에 쓴다."""
    pts = np.vstack([m.vertices for m in meshes])
    return trimesh.convex.convex_hull(pts)


def extrude(points, h, holes=None, axis='z'):
    """2D 다각형을 두께 h 로 돌출. axis='y' 면 XZ 평면 단면을 Y 방향으로."""
    poly = Polygon(points, holes or [])
    m = trimesh.creation.extrude_polygon(poly, h)
    if axis == 'y':
        # (u, v, w) -> (x=u, y=w, z=v): 회전 후 Y 가 음수로 가므로 중심을 맞춘다
        m.apply_transform(R(90, X))
        m.apply_translation([0, h, 0])
    elif axis == 'x':
        # (u, v, w) -> (x=w, y=u, z=v)
        m.apply_transform(np.array([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]]))
    return m


def tube(path, r, sections=12, closed=False):
    """경로를 따라가는 원형 관. 케이블, 호스, 파이프용."""
    p = np.array(path, dtype=float)
    n = len(p)
    tang = np.zeros_like(p)
    tang[1:-1] = p[2:] - p[:-2]
    tang[0] = p[1] - p[0]
    tang[-1] = p[-1] - p[-2]
    tang /= np.linalg.norm(tang, axis=1)[:, None]
    up = np.array([0, 0, 1.0])
    if abs(tang[0] @ up) > 0.95:
        up = np.array([1.0, 0, 0])
    nrm = np.cross(tang[0], up)
    nrm /= np.linalg.norm(nrm)
    verts, ang = [], np.linspace(0, 2 * math.pi, sections, endpoint=False)
    for i in range(n):
        if i:
            v = nrm - (nrm @ tang[i]) * tang[i]
            nrm = v / np.linalg.norm(v)
        bi = np.cross(tang[i], nrm)
        for a in ang:
            verts.append(p[i] + r * (math.cos(a) * nrm + math.sin(a) * bi))
    faces = []
    for i in range(n - 1):
        for j in range(sections):
            a, b = i * sections + j, i * sections + (j + 1) % sections
            c, d = a + sections, b + sections
            faces += [(a, b, d), (a, d, c)]
    verts.append(p[0])
    verts.append(p[-1])
    c0, c1 = len(verts) - 2, len(verts) - 1
    for j in range(sections):
        faces.append((c0, (j + 1) % sections, j))
        base = (n - 1) * sections
        faces.append((c1, base + j, base + (j + 1) % sections))
    m = trimesh.Trimesh(np.array(verts), np.array(faces), process=False)
    return m


def spline(pts, n=24):
    """Catmull-Rom 보간으로 부드러운 경로를 만든다."""
    p = np.array(pts, dtype=float)
    p = np.vstack([p[0], p, p[-1]])
    out = []
    seg = max(2, n // (len(pts) - 1))
    for i in range(1, len(p) - 2):
        for t in np.linspace(0, 1, seg, endpoint=False):
            t2, t3 = t * t, t * t * t
            out.append(0.5 * ((2 * p[i]) + (-p[i - 1] + p[i + 1]) * t
                              + (2 * p[i - 1] - 5 * p[i] + 4 * p[i + 1] - p[i + 2]) * t2
                              + (-p[i - 1] + 3 * p[i] - 3 * p[i + 1] + p[i + 2]) * t3))
    out.append(p[-2])
    return np.array(out)


def hbeam(length, h=30, b=30, tw=1.2, tf=1.8, axis='z'):
    """H형강. 기본은 Z 방향으로 세운 기둥."""
    pts = [(-b / 2, -h / 2), (b / 2, -h / 2), (b / 2, -h / 2 + tf), (tw / 2, -h / 2 + tf),
           (tw / 2, h / 2 - tf), (b / 2, h / 2 - tf), (b / 2, h / 2), (-b / 2, h / 2),
           (-b / 2, h / 2 - tf), (-tw / 2, h / 2 - tf), (-tw / 2, -h / 2 + tf), (-b / 2, -h / 2 + tf)]
    m = trimesh.creation.extrude_polygon(Polygon(pts), length)
    if axis == 'x':
        m.apply_transform(R(90, Y))
        m.apply_transform(R(90, X))
    elif axis == 'y':
        m.apply_transform(R(-90, X))
    return m


def sqtube(length, w=6, d=6, axis='z', bevel=0.5):
    """각관. 바닥(시작점) 기준."""
    m = box(w, d, length, bevel)
    m.apply_translation([0, 0, length / 2])
    if axis == 'x':
        m.apply_transform(R(90, Y))
    elif axis == 'y':
        m.apply_transform(R(-90, X))
    return m


def bolt_circle(r, n, br=1.2, bh=1.2, z=0, phase=0):
    out = []
    for i in range(n):
        a = phase + 2 * math.pi * i / n
        out.append(cyl(br, bh, 6, at=(r * math.cos(a), r * math.sin(a), z)))
    return trimesh.util.concatenate(out)


# ---------------------------------------------------------------- OBJ 출력

def _smooth_groups(mesh, angle_deg):
    """꺾임각이 작은 면끼리 묶어 스무딩 그룹 번호를 준다."""
    nf = len(mesh.faces)
    adj = mesh.face_adjacency
    ok = mesh.face_adjacency_angles < math.radians(angle_deg)
    comp = trimesh.graph.connected_component_labels(adj[ok], node_count=nf)
    # 이웃한 그룹끼리 번호가 겹치지 않게 1~30 범위에서 배정
    ncomp = comp.max() + 1 if nf else 0
    neigh = [set() for _ in range(ncomp)]
    for (a, b), o in zip(adj, ok):
        if not o and comp[a] != comp[b]:
            neigh[comp[a]].add(comp[b])
            neigh[comp[b]].add(comp[a])
    color = np.zeros(ncomp, dtype=int)
    for c in range(ncomp):
        used = {color[n] for n in neigh[c]}
        k = 1
        while k in used:
            k += 1
        color[c] = min(k, 30)
    return color[comp], comp


def tag(obj, link, w=None):
    """애니메이션용 링크 번호를 메시에 붙인다. w 를 주면 정점마다 다음 링크와 섞는 비율(0~1)."""
    items = obj.items if isinstance(obj, Asm) else [(obj, None)]
    for m, _ in items:
        if w is None:
            m.metadata['u'] = (link + 0.05) / 8.0
        else:
            ww = np.clip(np.asarray(w(m.vertices) if callable(w) else w, dtype=float), 0, 1)
            m.metadata['u'] = (link + 0.05 + 0.9 * ww) / 8.0
    return obj


def _chunks(meshes):
    """재질 하나에 속한 메시들을 링크 값별로 묶는다. (메시, 정점별 u) 목록."""
    groups, out = {}, []
    for m in meshes:
        u = m.metadata.get('uv', m.metadata.get('u'))
        if isinstance(u, np.ndarray):
            out.append((m.copy(), u))
        else:
            groups.setdefault(u, []).append(m)
    for u, ms in groups.items():
        m = trimesh.util.concatenate(ms) if len(ms) > 1 else ms[0].copy()
        m.merge_vertices()
        out.append((m, u))
    return out


def write_obj(asm, path, smooth_angle=38):
    """Asm 을 OBJ 로 저장. Y 를 뒤집어 언리얼 좌표와 맞춘다. 링크 번호가 있으면 UV 의 u 에 싣는다."""
    name = os.path.splitext(os.path.basename(path))[0]
    by_mat = {}
    for m, k in asm.items:
        by_mat.setdefault(k, []).append(m)
    uv = any(m.metadata.get('u') is not None or m.metadata.get('uv') is not None for m, _ in asm.items)
    lines = ['mtllib %s.mtl' % name, 'o %s' % name]
    vo, no = 1, 1
    for mat, meshes in by_mat.items():
        faces = []
        sgo = 0
        for m, u in _chunks(meshes):
            m.update_faces(m.nondegenerate_faces())
            if isinstance(u, np.ndarray) and len(u) != len(m.vertices):
                raise ValueError('링크 값 개수가 정점 수와 다름: ' + name)
            sg, comp = _smooth_groups(m, smooth_angle)
            # 면-정점 노멀: 같은 그룹 안에서 면적 가중 평균
            fn = m.face_normals * m.area_faces[:, None]
            key = comp[:, None] * (len(m.vertices) + 1) + m.faces
            uniq, inv = np.unique(key.ravel(), return_inverse=True)
            acc = np.zeros((len(uniq), 3))
            np.add.at(acc, inv, np.repeat(fn, 3, axis=0))
            acc /= np.maximum(np.linalg.norm(acc, axis=1), 1e-12)[:, None]
            ni = inv.reshape(-1, 3)
            v = m.vertices * [1, -1, 1]
            n = acc * [1, -1, 1]
            lines += ['v %.3f %.3f %.3f' % tuple(p) for p in v]
            lines += ['vn %.4f %.4f %.4f' % tuple(p) for p in n]
            if uv:
                if isinstance(u, np.ndarray) and u.ndim == 2:
                    lines += ['vt %.5f %.5f' % tuple(x) for x in u]
                else:
                    uu = np.full(len(v), 0.05 / 8.0 if u is None else u) if not isinstance(u, np.ndarray) else u
                    lines += ['vt %.5f 0.5' % x for x in uu]
            for fi in np.argsort(sg, kind='stable'):
                a, b, c = m.faces[fi] + vo
                na, nb, nc = ni[fi] + no
                faces.append((sg[fi] + sgo, a, c, b, na, nc, nb))
            vo += len(v)
            no += len(n)
            sgo += 31 if uv else 0
        lines.append('usemtl %s' % mat)
        cur = None
        for g, a, c, b, na, nc, nb in faces:
            if g != cur:
                cur = g
                lines.append('s %d' % cur)
            if uv:
                lines.append('f %d/%d/%d %d/%d/%d %d/%d/%d' % (a, a, na, c, c, nc, b, b, nb))
            else:
                lines.append('f %d//%d %d//%d %d//%d' % (a, na, c, nc, b, nb))
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    with open(os.path.splitext(path)[0] + '.mtl', 'w') as f:
        f.write(''.join('newmtl %s\nKd 0.6 0.6 0.6\n' % k for k in by_mat))
    return asm.tris()
