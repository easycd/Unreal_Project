"""로봇 기구학. 길이 cm, 각도 도. 로봇 좌표: +X 정면, Z 위. robot.py 의 관절 배치와 같다."""
import math

import numpy as np

J2X, J2Z, L2 = 33.0, 68.0, 105.0
A3, LF, LW = 22.0, 120.0, 15.0            # J3→전완 축 높이, J3→손목 중심 거리(x), 손목→장착면
LB = math.hypot(LF, A3)
B0 = math.atan2(A3, LF)
LIMITS = [(-185, 185), (-65, 125), (-110, 120), (-350, 350), (-125, 125), (-350, 350)]


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def frame(R, p):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p
    return M


def fk(q, tcp=(0, 0, 0)):
    """관절각 -> (손목 중심, 장착면 4x4, TCP 4x4, 팔꿈치(J3) 위치)."""
    q1, q2, q3, q4, q5, q6 = np.radians(q)
    R1 = rz(q1)
    R2 = R1 @ ry(q2)
    R3 = R2 @ ry(q3)
    j2 = R1 @ [J2X, 0, J2Z]
    j3 = j2 + R2 @ [0, 0, L2]
    w = j3 + R3 @ [LF, 0, A3]
    R6 = R3 @ rx(q4) @ ry(q5) @ rx(q6)
    fl = frame(R6, w + R6 @ [LW, 0, 0])
    return w, fl, fl @ frame(np.eye(3), tcp), j3


def _wrap(a, ref):
    """ref 에 가장 가까운 2π 배수 표현."""
    return a + 2 * math.pi * round((ref - a) / (2 * math.pi))


def ik(target, tcp=(0, 0, 0), prev=None):
    """TCP 목표(4x4, 로봇 좌표) -> 관절각(도). 도달 못 하면 None. 팔꿈치 위 자세만 쓴다."""
    prev = np.radians(prev if prev is not None else (0, 0, 0, 0, 30, 0))
    R = target[:3, :3]
    fl = target[:3, 3] - R @ np.asarray(tcp, float)
    w = fl - R[:, 0] * LW
    q1 = math.atan2(w[1], w[0])
    if abs(_wrap(q1, prev[0]) - prev[0]) > math.pi * 0.75 and math.hypot(w[0], w[1]) < 40:
        q1 = prev[0]
    r = math.hypot(w[0], w[1]) - J2X
    h = w[2] - J2Z
    D = math.hypot(r, h)
    if D > L2 + LB - 0.5 or D < abs(L2 - LB) + 5:
        return None
    al = math.atan2(h, r)
    de = math.acos((L2 * L2 + D * D - LB * LB) / (2 * L2 * D))
    q2 = math.pi / 2 - (al + de)
    e = math.atan2(h - L2 * math.cos(q2), r - L2 * math.sin(q2))
    q3 = (B0 - e) - q2
    M = (rz(q1) @ ry(q2 + q3)).T @ R
    cb = max(-1.0, min(1.0, M[0, 0]))
    best = None
    for sgn in (1, -1):
        b = sgn * math.acos(cb)
        if abs(math.sin(b)) < 1e-4:
            a, c = prev[3], math.atan2(M[2, 1], M[1, 1]) - prev[3]
        else:
            a = math.atan2(sgn * M[1, 0], -sgn * M[2, 0])
            c = math.atan2(sgn * M[0, 1], sgn * M[0, 2])
        a, c = _wrap(a, prev[3]), _wrap(c, prev[5])
        cost = abs(a - prev[3]) + abs(b - prev[4]) * 0.5 + abs(c - prev[5])
        if best is None or cost < best[0]:
            best = (cost, a, b, c)
    q = np.degrees([_wrap(q1, prev[0]), q2, q3, best[1], best[2], best[3]])
    for v, (lo, hi) in zip(q, LIMITS):
        if v < lo or v > hi:
            return None
    if np.abs(fk(q, tcp)[2] - target).max() > 1e-4:      # 어깨 뒤로 넘어간 자세 등 식이 안 맞는 경우
        return None
    return q


def look(xdir, zhint):
    """접근 방향 xdir 을 툴 X 로, zhint 에 가장 가까운 방향을 툴 Z 로 하는 회전."""
    x = np.asarray(xdir, float)
    x = x / np.linalg.norm(x)
    z = np.asarray(zhint, float)
    z = z - (z @ x) * x
    if np.linalg.norm(z) < 1e-6:
        z = np.array([0, 0, 1.0]) - x[2] * x
        if np.linalg.norm(z) < 1e-6:
            z = np.array([1.0, 0, 0])
    z = z / np.linalg.norm(z)
    return np.c_[x, np.cross(z, x), z]


def base_frame(x, y, z, yaw):
    """로봇 받침 위치(cm)와 방향(도) -> 월드 4x4."""
    return frame(rz(math.radians(yaw)), [x, y, z])


if __name__ == '__main__':
    rng = np.random.default_rng(1)
    bad = 0
    for _ in range(2000):
        q = np.array([rng.uniform(-170, 170), rng.uniform(-40, 80), rng.uniform(-60, 90), rng.uniform(-170, 170),
                      rng.choice([-1, 1]) * rng.uniform(8, 115), rng.uniform(-170, 170)])
        tcp = (97.5, 0, -10)
        T = fk(q, tcp)[2]
        q2 = ik(T, tcp, prev=q)
        if q2 is None or np.abs(fk(q2, tcp)[2] - T).max() > 1e-6:
            bad += 1
    print('ik round trip failures:', bad)
