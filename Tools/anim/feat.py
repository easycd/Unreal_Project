"""차체 부품별 작업 위치(용접 타점, 실러·브레이징·헤밍 경로, 검사점, 체결점). 좌표는 차체 좌표(cm).
타점은 (위치 p, 판 법선 n, 판 안쪽 방향 d) 로 준다. 건은 d 방향으로 들어가 플랜지를 문다."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'meshgen'))
import car  # noqa: E402


def _unit(v):
    v = np.asarray(v, float)
    return v / max(np.linalg.norm(v), 1e-9)


def side_point(x, z, off=0.0):
    """옆면 곡면 위의 점과 바깥 법선 (LH)."""
    y = float(car.side_y(x, z)) - off
    e = 0.5
    dydx = (float(car.side_y(x + e, z)) - float(car.side_y(x - e, z))) / (2 * e)
    dydz = (float(car.side_y(x, z + e)) - float(car.side_y(x, z - e))) / (2 * e)
    return np.array([x, y, z]), _unit([-dydx, 1.0, -dydz])


def _walk(poly, step, closed=True):
    """다각형 둘레를 step 간격으로 걷는다. (점, 진행 방향) 목록."""
    p = np.array(poly, float)
    if closed:
        p = np.vstack([p, p[0]])
    seg = np.diff(p, axis=0)
    ln = np.linalg.norm(seg, axis=1)
    tot = ln.sum()
    out = []
    for s in np.arange(step / 2, tot, step):
        i = int(np.searchsorted(np.cumsum(ln), s))
        i = min(i, len(ln) - 1)
        t = (s - (np.cumsum(ln)[i] - ln[i])) / ln[i]
        out.append((p[i] + seg[i] * t, seg[i] / ln[i]))
    return out


def _ring(poly, step, grow, off=2.0):
    """개구부 둘레 플랜지. grow>0 이면 개구부 바깥(판 쪽)으로 그만큼 들어간 선."""
    ccw = car.Polygon(poly).exterior.is_ccw
    out = []
    for q, t in _walk(poly, step):
        nrm = np.array([t[1], -t[0]]) if ccw else np.array([-t[1], t[0]])     # 다각형 바깥 = 판 쪽
        c = q + nrm * grow
        p, n = side_point(c[0], c[1], off)
        d = _unit([nrm[0], 0, nrm[1]] - n * (n @ [nrm[0], 0, nrm[1]]))
        out.append({'p': p, 'n': n, 'd': d})
    return out


def _mirror(fs):
    out = []
    for f in fs:
        g = {k: (np.asarray(v) * [1, -1, 1] if k in ('p', 'n', 'd') else v) for k, v in f.items()}
        out.append(g)
    return out


def _line(p0, p1, step, n, d=None):
    p0, p1 = np.array(p0, float), np.array(p1, float)
    m = max(2, int(np.linalg.norm(p1 - p0) / step) + 1)
    return [{'p': p0 + (p1 - p0) * t, 'n': _unit(n), 'd': None if d is None else _unit(d)} for t in np.linspace(0, 1, m)]


def side_welds(step=10.0):
    """사이드(LH) 타점: 도어 개구 플랜지, 실 하단, 루프 레일, 리어 휠아치."""
    f = _ring(car.rounded(car.FD_OPEN, 6), step, 1.8) + _ring(car.rounded(car.RD_OPEN, 6), step, 1.8)
    for x in np.arange(-92, 118, step * 1.2):                       # 실 하단 플랜지
        p, n = side_point(x, 3.0, 2.0)
        f.append({'p': p, 'n': n, 'd': np.array([0, 0, 1.0])})
    xs, zs = zip(*car.ROOF_TOP[::-1])
    for x in np.arange(-80, 42, step * 1.2):                        # 루프 레일
        z = float(np.interp(x, xs, zs)) - 2.2
        p, n = side_point(x, z, 1.0)
        f.append({'p': p, 'n': n, 'd': _unit([0, -0.3, -1.0] - n * (n @ [0, -0.3, -1.0]))})
    for a in np.linspace(165, 15, 9):                               # 리어 휠아치
        x, z = car.RA + (car.WR + 2.5) * math.cos(math.radians(a)), car.WZ + (car.WR + 2.5) * math.sin(math.radians(a))
        p, n = side_point(x, z, 1.5)
        r = np.array([math.cos(math.radians(a)), 0, math.sin(math.radians(a))])
        f.append({'p': p, 'n': n, 'd': _unit(r - n * (n @ r))})
    return f


def underbody_welds(step=9.0):
    """언더보디 타점. 세워진 플랜지를 위에서 내려와 문다."""
    f, dn = [], (0, 0, -1)
    for s in (1, -1):
        f += _line((-90, s * 77.5, 15), (112, s * 77.5, 15), step, (0, s, 0), dn)                 # 실 이너 상단
        f += _line((-88, s * 24, 14), (108, s * 24, 14), step * 1.2, (0, s, 0), dn)               # 터널 옆
        for x in (72, 30, -42):
            f += _line((x, s * 28, 18), (x, s * 74, 18), step, (1, 0, 0), dn)                     # 시트 크로스
        f += _line((car.X_DASH, s * 22, 91), (car.X_DASH, s * 80, 91), step, (1, 0, 0), dn)       # 대시 상단
        f += _line((140, s * 42, 45), (232, s * 42, 45), step, (0, s, 0), dn)                     # 프런트 사이드 멤버
        f += _line((car.FA - 22, s * 58, 49), (car.FA + 22, s * 58, 49), step, (0, s, 0), dn)     # 쇼크 타워
        f += _line((126, s * 78, 87), (184, s * 78, 82), step, (0, s, 0), dn)                     # 펜더 어퍼 멤버
        f += _line((-108, s * 51, 33), (-230, s * 51, 33), step, (0, s, 0), dn)                   # 리어 사이드 멤버
        f += _line((car.X_KICK - 4, s * 22, 33), (car.X_KICK - 4, s * 78, 33), step, (1, 0, 0), dn)   # 킥업
        f += _line((-150, s * 30, 33), (-150, s * 76, 33), step, (1, 0, 0), dn)                   # 리어 크로스
    f += _line((car.X_REAR, -78, 61), (car.X_REAR, 78, 61), step, (1, 0, 0), dn)                  # 리어 패널 상단
    f += _line((236, -70, 71), (236, 70, 71), step, (1, 0, 0), dn)                                # 프런트 엔드
    return f


def upper_welds(step=11.0):
    """루프·패키지 트레이 타점."""
    f = []
    for x, d in ((43, (-1, 0, 0)), (-83, (1, 0, 0))):                                                # 루프 헤더
        for y in np.arange(-52, 53, step):
            f.append({'p': np.array([x, y, float(car.roof_z(x, y)) - 0.6]), 'n': np.array([0, 0, 1.0]), 'd': np.array(d, float)})
    f += _line((-186, -62, 93), (-186, 62, 93), step, (0, 0, 1), (1, 0, 0))                          # 패키지 트레이 뒤
    for s in (1, -1):
        f += _line((-128, s * 72, 91.5), (-182, s * 68, 91.5), step, (0, 0, 1), (0, -s, 0))          # 패키지 트레이 옆
    return f


def roof_seam(side=1, step=5.0):
    """루프 레이저 브레이징 이음(루프 디치). 앞에서 뒤로 가는 경로."""
    out = []
    for x in np.arange(44, -85, -step):
        y = side * 60.5
        out.append({'p': np.array([x, y, float(car.roof_z(x, y)) + 0.2]), 'n': _unit([0, side * 0.35, 1.0])})
    return out


def perimeter(part, step=6.0, inset=1.5):
    """무빙 파트 둘레(헤밍·실러 경로). 닫힌 경로."""
    if part.startswith('Door'):
        poly = car.shrink(car.rounded(car.FD_OPEN if part[4] == 'F' else car.RD_OPEN, 6), 0.6 + inset)
        pts = []
        for q, _ in _walk(poly, step):
            p, n = side_point(q[0], q[1], 0.0)
            pts.append({'p': p, 'n': n})
        return pts if part.endswith('L') else _mirror(pts)
    if part.startswith('Fender'):
        top = [(x, float(car.hood_z(x)) - 1.5) for x in np.linspace(114, 236, 12)]
        arch = car.arc(car.FA, car.WZ, car.WR + 2, 20, 160, 12)
        pts = []
        for x, z in top + arch:
            p, n = side_point(x, z, 0.0)
            pts.append({'p': p, 'n': n})
        return pts if part.endswith('LH') else _mirror(pts)
    if part == 'Hood':
        loop = [(114, -82), (114, 82), (236, 76), (241, 0), (236, -76)]
        return [{'p': np.array([q[0], q[1], float(car.hood_z(q[0])) + 3.2 - 7.5 * (abs(q[1]) / 84.0) ** 2.6]), 'n': np.array([0, 0, 1.0])}
                for q, _ in _walk(loop, step)]
    if part == 'TrunkLid':
        loop = [(-193, -76), (-193, 76), (-236, 74), (-236, -74)]
        return [{'p': np.array([q[0], q[1], float(np.interp(q[0], [-240, -190], [96.2, 100.6])) + 1.2 - 5.0 * (abs(q[1]) / 80.0) ** 2.4]),
                 'n': np.array([0, 0, 1.0])} for q, _ in _walk(loop, step)]
    if part == 'Roof':
        loop = [(42, -56), (42, 56), (-81, 55), (-81, -55)]
        return [{'p': np.array([q[0], q[1], float(car.roof_z(q[0], q[1]))]), 'n': np.array([0, 0, 1.0])} for q, _ in _walk(loop, step)]
    raise KeyError(part)


def wheel_arch(side=1, step=5.0):
    """리어 휠아치 헤밍 경로."""
    pts = []
    for a in np.arange(172, 8, -step / (car.WR + 1) * 57.3):
        x, z = car.RA + (car.WR + 1) * math.cos(math.radians(a)), car.WZ + (car.WR + 1) * math.sin(math.radians(a))
        p, n = side_point(x, z, 0.0)
        pts.append({'p': p * [1, side, 1], 'n': n * [1, side, 1]})
    return pts


def hinges(part):
    """힌지·체결 위치."""
    if part.startswith('Door'):
        x = 116.0 if part[4] == 'F' else -6.0
        pts = [{'p': side_point(x - 6, z, -0.5)[0], 'n': side_point(x - 6, z, 0)[1]} for z in (34, 54, 74)]
        return pts if part.endswith('L') else _mirror(pts)
    if part == 'Hood':
        return [{'p': np.array([116.0, s * y, 93.0]), 'n': np.array([0, 0, 1.0])} for s in (1, -1) for y in (70, 58)]
    if part == 'TrunkLid':
        return [{'p': np.array([-193.0, s * y, 101.0]), 'n': np.array([0, 0, 1.0])} for s in (1, -1) for y in (66, 54)]
    if part.startswith('Fender'):
        pts = [{'p': np.array([x, 86.0, float(car.hood_z(x)) - 1.0]), 'n': _unit([0, 0.4, 1.0])} for x in (130, 160, 190, 220)]
        return pts if part.endswith('LH') else _mirror(pts)
    raise KeyError(part)


def edge_welds(part, step=13.0):
    """무빙 파트·루프 가장자리 타점. 건은 바깥에서 가장자리를 문다."""
    pts = perimeter(part, step, 2.5)
    c = np.mean([f['p'] for f in pts], axis=0)
    for f in pts:
        v = c - f['p']
        f['d'] = _unit(v - f['n'] * (f['n'] @ v))
    return pts


def seal_paths(stage='Underbody'):
    """실러 경로."""
    paths = []
    if stage == 'Underbody':
        for s in (1, -1):
            paths.append(_line((-88, s * 70, 10.5), (108, s * 70, 10.5), 6, (0, 0, 1)))
            paths.append(_line((-88, s * 32, 10.5), (108, s * 32, 10.5), 6, (0, 0, 1)))
        return paths
    for s in (1, -1):                                   # 차체: 사이드실 바깥 이음
        sill = []
        for x in np.arange(-90, 112, 6.0):
            p, n = side_point(x, 6.0, -0.3)
            sill.append({'p': p * [1, s, 1], 'n': n * [1, s, 1]})
        paths.append(sill)
    return paths


def inspect_points(stage):
    """비전 검사점: 표면 위의 점과 법선."""
    pts = []
    if stage == 'Underbody':
        for x in (-200, -140, -60, 20, 90, 170, 215):
            for s in (1, -1):
                pts.append({'p': np.array([x, s * 60.0, 34.0 if x < -100 else (46.0 if x > 120 else 12.0)]), 'n': np.array([0, s * 0.3, 1.0])})
        return pts
    for x, z in ((100, 60), (62, 108), (4, 70), (-52, 108), (-100, 60), (-170, 80), (-215, 60), (170, 60), (-30, 126), (40, 126)):
        if stage != 'Complete' and x > 124:
            continue
        p, n = side_point(x, z, -0.5)
        pts.append({'p': p, 'n': n})
    return pts + _mirror(pts)


PART_SIDE = {'L': 1, 'R': -1}


def welds_for(parts):
    """부품 이름 목록 -> 그 부품들에 걸린 타점."""
    f = []
    names = set()
    for p in parts:
        names |= set(car.ASSY.get(p, [p]))
    if names & {'SideOuterLH', 'SideInnerLH'}:
        f += side_welds(8.0)
    if names & {'SideOuterRH', 'SideInnerRH'}:
        f += _mirror(side_welds(8.0))
    if names & {'CenterFloor', 'FrontModule', 'RearFloor'}:
        ub = underbody_welds()
        if 'FrontModule' not in names:
            ub = [w for w in ub if w['p'][0] < car.X_DASH - 5]
        if 'RearFloor' not in names:
            ub = [w for w in ub if w['p'][0] > car.X_KICK + 2]
        if 'CenterFloor' not in names:
            ub = [w for w in ub if not (car.X_KICK + 2 < w['p'][0] < car.X_DASH - 5)]
        f += ub
    if names & {'Roof', 'PackageTray', 'RoofBowsF'}:
        f += upper_welds()
    return f


if __name__ == '__main__':
    print('side', len(side_welds()), 'underbody', len(underbody_welds()), 'upper', len(upper_welds()))
    print('roof seam', len(roof_seam()), 'door perimeter', len(perimeter('DoorFL')), 'hood', len(perimeter('Hood')))
