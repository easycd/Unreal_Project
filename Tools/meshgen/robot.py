"""6축 스폿용접 로봇(가반하중 220kg급)과 툴. 로봇은 +X 를 바라본다."""
import math

import numpy as np
import trimesh

from geo import (Asm, R, T, X, Y, Z, bolt_circle, box, box0, cyl, extrude, hull,
                 lathe, mv, ring, rot, sphere, spline, sqtube, tag, tube)

PAINT, DARK, STEEL, RUBBER = 'M_RobotPaint', 'M_RobotDark', 'M_Steel', 'M_Rubber'
ACCENT, COPPER, ALU, HOSE = 'M_RobotAccent', 'M_Copper', 'M_Aluminum', 'M_HoseBlue'
GUN, GLASS, YELLOW = 'M_GunBody', 'M_Lens', 'M_SafetyYellow'

# 관절 위치 (영점 자세)
J2 = np.array([33.0, 0, 68.0])
L2 = 105.0
J3 = J2 + [0, 0, L2]
A3 = 22.0                      # J3 축에서 전완 축까지 높이
FZ = J3[2] + A3                # 전완 축 높이 195
WX = J3[0] + 120.0             # 손목 중심 x
FLANGE = WX + 15.0             # 툴 장착면 x
ARM_Y = 20.0                   # 하완 중심의 y 오프셋


def motor(r, length, axis, at, flip=False, cap=ACCENT):
    """서보모터: 본체, 방열 홈, 엔코더 캡. at 에서 축 방향으로 뻗는다 (flip 이면 반대쪽)."""
    d = np.array({'x': X, 'y': Y, 'z': Z}[axis], dtype=float)
    a = Asm()
    a.add(cyl(r, length * 0.72, 24, axis, bevel=0.6), DARK)
    for i in range(4):
        a.add(mv(ring(r + 0.5, r - 0.2, length * 0.06, 24, axis), *(d * length * (0.1 + 0.15 * i))), DARK)
    a.add(mv(cyl(r * 0.82, length * 0.28, 24, axis, bevel=1.0), *(d * length * 0.72)), cap)
    if flip:
        a.xf(R(180, Z if axis != 'z' else X))
    return a.xf(T(*at))


def balancer(p0, p1):
    """밸런서 스프링 실린더. p0(터릿 쪽)에서 p1(하완 쪽)까지."""
    p0, p1 = np.array(p0, float), np.array(p1, float)
    ln = np.linalg.norm(p1 - p0)
    a = Asm()
    a.add(cyl(8.5, ln * 0.6, 24, bevel=1.0, at=(0, 0, 4)), DARK)
    a.add(cyl(9.2, 3, 24, at=(0, 0, ln * 0.6 + 1)), STEEL)
    a.add(cyl(3, ln * 0.4, 16, at=(0, 0, ln * 0.6)), STEEL)
    a.add(cyl(4.5, 9, 16, 'y', center=True, at=(0, 0, ln)), STEEL)
    a.add(cyl(4.5, 9, 16, 'y', center=True), STEEL)
    M = trimesh.geometry.align_vectors([0, 0, 1], (p1 - p0) / ln)
    M[:3, 3] = p0
    return a.xf(M)


BAL0 = np.array([-22.0, ARM_Y + 14, 82.0])            # 터릿 쪽 지지점
BAL1 = np.array([J2[0], ARM_Y + 14, J2[2] + 70])       # 하완 쪽 지지점


def part_base():
    a = Asm()
    a.add(box0(80, 80, 4, 1.0), STEEL)
    for sx in (-1, 1):
        for sy in (-1, 1):
            a.add(cyl(2.4, 2.2, 6, at=(sx * 33, sy * 33, 4)), DARK)
            a.add(cyl(1.3, 4.5, 8, at=(sx * 33, sy * 33, 4)), STEEL)
    a.add(lathe([(0, 4), (37, 4), (37, 11), (35, 13), (31, 17), (31, 33), (33.5, 35), (33.5, 40), (0, 40)], 40), PAINT)
    a.add(bolt_circle(34.2, 12, 1.1, 1.4, 11.4), STEEL)
    a.add(box(18, 30, 17, 1.5, at=(-37, 0, 22)), DARK)       # 커넥터 박스
    for y in (-9, 0, 9):
        a.add(cyl(2.6, 4, 12, 'x', at=(-50, y, 22)), STEEL)
    a.add(box(1.0, 14, 5, 0, at=(31.2, 0, 26)), ACCENT)        # 명판
    return a


def part_turret():
    """J1: Z 축 회전. 원점은 로봇 원점."""
    a = Asm()
    a.add(cyl(33, 9, 40, bevel=1.2, at=(0, 0, 40)), PAINT)
    body = hull(cyl(30, 6, 28, at=(0, 0, 48)),
                cyl(23, 34, 28, 'y', center=True, at=(J2[0], -6, J2[2])),
                box(34, 40, 26, 4, at=(-10, -4, 64)))
    a.add(body, PAINT)
    a.add(cyl(19, 3, 28, 'y', at=(J2[0], -26, J2[2])), DARK)      # J2 감속기 덮개
    a.add(bolt_circle(16, 10, 0.9, 1.2, 0).apply_transform(R(-90, X)).apply_translation([J2[0], -27, J2[2]]), STEEL)
    a.merge(motor(10.5, 30, 'y', (J2[0], -29, J2[2]), flip=True))
    a.merge(motor(9.5, 30, 'z', (-14, -8, 76)))                   # J1 모터
    # 밸런서 받침
    a.add(hull(box(16, 10, 10, 2, at=(-18, ARM_Y + 3, 68)), box(12, 5, 14, 1.5, at=(BAL0[0], ARM_Y + 7, BAL0[2] - 2))), PAINT)
    a.add(cyl(3, 14, 16, 'y', at=(BAL0[0], ARM_Y + 6, BAL0[2])), STEEL)
    return a


def part_lower():
    """J2: Y 축 회전. 하완과 밸런서."""
    a = Asm()
    y0, th = ARM_Y - 8, 16
    a.add(hull(cyl(21, th, 32, 'y', at=(J2[0], y0, J2[2])),
               cyl(16, th, 32, 'y', at=(J3[0], y0, J3[2]))), PAINT)
    a.add(hull(cyl(13, 2.5, 24, 'y', at=(J2[0], y0 + th, J2[2] + 16)),
               cyl(9, 2.5, 24, 'y', at=(J3[0], y0 + th, J3[2] - 14))), PAINT)   # 보강 리브
    a.add(cyl(17.5, 3, 32, 'y', bevel=0.8, at=(J2[0], y0 + th, J2[2])), DARK)
    a.add(cyl(12.5, 3, 32, 'y', bevel=0.8, at=(J3[0], y0 + th, J3[2])), DARK)
    for c, r in ((J2, 15), (J3, 10.5)):
        a.add(bolt_circle(r, 8, 0.8, 1.0, 0).apply_transform(R(-90, X)).apply_translation([c[0], y0 + th + 3.9, c[2]]), STEEL)
    a.add(box(10, 7, 12, 1.5, at=(BAL1[0], ARM_Y + 10, BAL1[2])), PAINT)
    a.add(cyl(3, 12, 16, 'y', at=(BAL1[0], ARM_Y + 8, BAL1[2])), STEEL)
    # 하완을 따라 올라가는 케이블
    a.add(tube(spline([(J2[0] - 16, 6, J2[2] + 8), (J2[0] - 20, 9, J2[2] + 40),
                       (J3[0] - 17, 9, J3[2] - 30), (J3[0] - 14, 4, J3[2] + 4)], 20), 3.2, 10), RUBBER)
    return a


def part_upper():
    """J3: Y 축 회전. 상완 하우징과 후방 모터."""
    a = Asm()
    a.add(hull(cyl(17, 26, 32, 'y', at=(J3[0], -14, J3[2])),
               box(52, 26, 28, 5, at=(J3[0] + 4, -1, FZ))), PAINT)
    a.merge(motor(10, 26, 'y', (J3[0], -14, J3[2]), flip=True))
    for dy, dz in ((0, 7.5), (-7.5, -5.5), (7.5, -5.5)):
        a.merge(motor(6.2, 24, 'x', (J3[0] - 20, -1 + dy, FZ + dz), flip=True))
    a.add(ring(15.5, 13, 3, 32, 'x', at=(J3[0] + 30, 0, FZ)), DARK)
    # 드레스팩 받침
    a.add(box(10, 8, 6, 1, at=(J3[0] - 4, 0, FZ + 16)), DARK)
    return a


def part_forearm():
    """J4: 전완 축(X) 회전."""
    a = Asm()
    x0 = J3[0] + 33
    a.add(lathe([(0, 0), (14, 0), (14, 6), (13, 10), (10.5, WX - x0 - 34), (10.5, WX - x0 - 24), (0, WX - x0 - 24)], 32, 'x')
          .apply_translation([x0, 0, FZ]), PAINT)
    for s in (-1, 1):
        a.add(hull(box(6, 4.5, 20, 1, at=(WX - 26, s * 10.5, FZ)),
                   cyl(9.5, 4.5, 24, 'y', center=True, at=(WX, s * 10.5, FZ))), PAINT)
        a.add(cyl(7, 1.2, 24, 'y', center=True, at=(WX, s * 13.3, FZ)), DARK)
    a.add(ring(11.2, 10.3, 5, 32, 'x', at=(x0 + 30, 0, FZ)), ACCENT)
    return a


def part_wrist():
    """J5: Y 축 회전."""
    a = Asm()
    a.add(hull(cyl(8.6, 16, 24, 'y', center=True, at=(WX, 0, FZ)),
               cyl(8.2, 4, 24, 'x', at=(WX + 6, 0, FZ))), PAINT)
    a.add(cyl(8.6, 2, 24, 'x', at=(WX + 10, 0, FZ)), DARK)
    return a


def part_flange():
    """J6: X 축 회전. 툴 장착면."""
    a = Asm()
    a.add(cyl(8, 3, 32, 'x', bevel=0.4, at=(WX + 12, 0, FZ)), STEEL)
    a.add(bolt_circle(6.2, 8, 0.6, 0.6, 0).apply_transform(R(90, Y)).apply_translation([WX + 15, 0, FZ]), DARK)
    return a


PARTS = [part_base, part_turret, part_lower, part_upper, part_forearm, part_wrist, part_flange]


def chain(q):
    """관절각(도) -> 각 파트의 변환 행렬과 툴 프레임."""
    q1, q2, q3, q4, q5, q6 = q
    w = [WX, 0, FZ]
    T1 = R(q1, Z)
    T2 = T1 @ R(q2, Y, J2)
    T3 = T2 @ R(q3, Y, J3)
    T4 = T3 @ R(q4, X, [0, 0, FZ])
    T5 = T4 @ R(q5, Y, w)
    T6 = T5 @ R(q6, X, w)
    return [np.eye(4), T1, T2, T3, T4, T5, T6], T6 @ T(FLANGE, 0, FZ)


def dresspack(Ts, tool_T):
    """상완 뒤에서 손목을 넘어 툴까지 가는 호스 다발."""
    a = Asm()
    T3 = Ts[3]

    def p3(x, y, z):
        return (T3 @ [x, y, z, 1])[:3]

    def pt(x, y, z):
        return (tool_T @ [x, y, z, 1])[:3]

    path = [p3(J3[0] - 30, 0, FZ + 14), p3(J3[0] - 4, 0, FZ + 22), p3(J3[0] + 50, 0, FZ + 24),
            p3(WX - 30, 0, FZ + 27), pt(-4, 0, 26), pt(12, 0, 22)]
    a.add(tube(spline(path, 40), 4.6, 12), RUBBER)
    for i in (2, 3):
        m = ring(6.2, 4.4, 3.5, 16, 'x', center=True)
        M = T3.copy()
        M[:3, 3] = path[i]
        a.add(m.apply_transform(M), DARK)
    return a


# ------------------------------------------------------------------ 툴
# 툴은 장착면이 원점, +X 가 전방.

def _adapter(a, length=8):
    a.add(cyl(8.5, 2.5, 24, 'x'), STEEL)
    a.add(box(length, 22, 22, 2, at=(2.5 + length / 2, 0, 0)), DARK)
    return 2.5 + length


def tool_spot_x():
    """X형 서보 스폿건."""
    a = Asm()
    x0 = _adapter(a)
    a.add(box(34, 24, 30, 2.5, at=(x0 + 17, 0, 6)), GUN)              # 트랜스
    for i in range(6):
        a.add(box(30, 25, 0.8, 0, at=(x0 + 17, 0, -4 + i * 4.2)), DARK)
    piv = np.array([x0 + 42.0, 0, 0])
    a.add(cyl(5, 20, 20, 'y', center=True, at=tuple(piv)), STEEL)
    for s in (1, -1):                                                    # 양쪽 암
        prof = [(0, 5), (0, 14), (26, 16), (52, 9), (54, 2), (48, 1), (24, 7)]
        arm = extrude([(px, s * pz) for px, pz in prof][::s], 7, axis='y')
        arm.apply_translation([piv[0] - 6, -3.5, 0])
        a.add(arm, COPPER)
        tipx = piv[0] + 45
        a.add(cyl(2.2, 8, 16, at=(tipx, 0, 3.4 if s > 0 else -11.4)), COPPER)
        tip = lathe([(0, 0), (1.6, 0), (1.6, 2.2), (0.8, 3.2), (0, 3.2)], 16)
        if s > 0:
            tip.apply_transform(R(180, X))
        a.add(tip.apply_translation([tipx, 0, 3.4 * s]), COPPER)
    a.merge(motor(6, 26, 'x', (x0 + 2, 0, 28)))                          # 가압 서보
    a.add(cyl(2.4, 30, 12, 'x', at=(x0 + 28, 0, 28)), STEEL)
    a.add(hull(box(6, 8, 6, 1, at=(x0 + 58, 0, 28)), box(8, 7, 6, 1, at=(piv[0] + 22, 0, 15))), DARK)
    for y in (-6, 6):                                                    # 냉각수 호스
        a.add(tube(spline([(x0 + 4, y, 20), (x0 + 30, y * 1.6, 24), (piv[0] + 16, y, 14), (piv[0] + 40, y * 0.5, 9)], 16), 1.1, 8), HOSE)
    a.add(tube(spline([(x0 + 30, 12.5, 4), (piv[0] + 6, 9, -2), (piv[0] + 30, 5, -8)], 12), 2.0, 8), COPPER)   # 션트
    return a


def tool_spot_c():
    """C형 서보 스폿건. 목(개구부)이 전방을 향한다."""
    a = Asm()
    x0 = _adapter(a)
    a.add(box(30, 24, 28, 2.5, at=(x0 + 15, 0, 8)), GUN)
    for i in range(5):
        a.add(box(26, 25, 0.8, 0, at=(x0 + 15, 0, 0 + i * 4.2)), DARK)
    cx = x0 + 30
    prof = [(0, 14), (46, 14), (50, 10), (50, 6), (14, 6), (10, 2), (10, -34), (14, -38), (50, -38),
            (50, -46), (46, -50), (4, -50), (0, -46)]
    c = extrude(prof, 7, axis='y')
    c.apply_translation([cx, -3.5, 0])
    a.add(c, COPPER)
    ex = cx + 40
    a.merge(motor(6.5, 28, 'z', (ex, 0, 14)))                            # 가압 서보 (위)
    a.add(cyl(2.6, 26, 16, at=(ex, 0, -20)), STEEL)                      # 가동 로드
    a.add(cyl(2.0, 6, 16, at=(ex, 0, -24)), COPPER)
    a.add(lathe([(0, 0), (1.6, 0), (1.6, 2.4), (0.8, 3.4), (0, 3.4)], 16).apply_transform(R(180, X)).apply_translation([ex, 0, -24]), COPPER)
    a.add(cyl(2.2, 8, 16, at=(ex, 0, -38)), COPPER)                      # 고정 전극
    a.add(lathe([(0, 0), (1.6, 0), (1.6, 2.4), (0.8, 3.4), (0, 3.4)], 16).apply_translation([ex, 0, -30]), COPPER)
    for y in (-6, 6):
        a.add(tube(spline([(x0 + 6, y, 22), (cx + 8, y * 1.5, 26), (cx + 24, y, 18), (ex - 6, y * 0.6, 16)], 16), 1.1, 8), HOSE)
    return a


def tool_gripper(hh=85, hw=55):
    """패널 핸들링 그리퍼: 알루미늄 프레임 + 클램프 + 위치결정 핀. hh, hw 는 프레임 반높이·반폭."""
    a = Asm()
    x0 = _adapter(a, 10)
    a.add(cyl(6, 22, 20, 'x', at=(x0, 0, 0)), ALU)
    fx = x0 + 22
    for y in (-hw, hw):
        a.add(sqtube(2 * hh, 8, 8, 'z').apply_translation([fx, y, -hh]), ALU)
    for z in (-hh + 5, 0, hh - 5):
        a.add(sqtube(2 * hw + 8, 8, 8, 'y').apply_translation([fx, -hw - 4, z]), ALU)
    a.add(box(10, 40, 40, 2, at=(fx - 4, 0, 0)), DARK)
    for y in (-hw, hw):
        for z in (-hh + 15, 0, hh - 15):
            a.add(box(14, 9, 12, 1.5, at=(fx + 10, y, z)), DARK)          # 클램프 실린더
            a.add(cyl(3.2, 16, 12, 'x', at=(fx + 16, y, z)), STEEL)
            a.add(box(5, 10, 3, 0.6, at=(fx + 33, y, z + 3)), YELLOW)     # 클램프 암
            a.add(box(5, 10, 3, 0.6, at=(fx + 33, y, z - 3)), STEEL)
    for y, z in ((-hw * 0.55, hh * 0.47), (hw * 0.55, -hh * 0.47)):
        a.add(cyl(2.2, 18, 12, 'x', at=(fx + 4, y, z)), STEEL)
        a.add(lathe([(0, 0), (1.6, 0), (1.6, 3), (0.5, 5.5), (0, 5.5)], 12, 'x').apply_translation([fx + 22, y, z]), STEEL)
    a.add(tube(spline([(x0 + 4, 8, 10), (fx + 2, hw * 0.55, hh * 0.47), (fx + 6, hw - 3, hh - 19)], 12), 1.2, 8), HOSE)
    a.add(tube(spline([(x0 + 4, -8, 10), (fx + 2, -hw * 0.55, -hh * 0.47), (fx + 6, -hw + 3, -hh + 19)], 12), 1.2, 8), HOSE)
    return a


def tool_bolt():
    """서보 너트러너: 힌지 볼트 체결용. 스핀들 2축."""
    a = Asm()
    x0 = _adapter(a, 8)
    a.add(box(20, 26, 16, 2, at=(x0 + 10, 0, 0)), ALU)
    for y in (-7, 7):
        a.merge(motor(4.2, 22, 'x', (x0 + 2, y, 13)))
        a.add(cyl(3.0, 30, 16, 'x', at=(x0 + 20, y, 0)), STEEL)
        a.add(cyl(1.5, 14, 12, 'x', at=(x0 + 50, y, 0)), DARK)
        a.add(cyl(2.0, 5, 6, 'x', at=(x0 + 62, y, 0)), STEEL)            # 소켓
    a.add(box(6, 18, 5, 1, at=(x0 + 46, 0, 0)), ALU)
    a.add(tube(spline([(x0 + 6, 0, 22), (x0 - 6, 0, 30), (x0 - 16, 0, 28)], 10), 1.6, 8), RUBBER)
    return a


def tool_sealer():
    """실러 도포 건."""
    a = Asm()
    x0 = _adapter(a, 6)
    a.add(box(22, 12, 14, 1.5, at=(x0 + 11, 0, 0)), ALU)
    a.add(cyl(4.5, 16, 20, 'x', at=(x0 + 22, 0, 0)), STEEL)
    a.add(lathe([(0, 0), (3, 0), (3, 4), (1.2, 12), (0.5, 22), (0, 22)], 16, 'x').apply_translation([x0 + 38, 0, 0]), STEEL)
    a.add(cyl(3.5, 14, 16, at=(x0 + 12, 0, 7)), DARK)
    a.add(tube(spline([(x0 + 12, 0, 21), (x0 + 6, 0, 34), (x0 - 12, 0, 36)], 12), 2.2, 10), RUBBER)
    return a


def tool_vision():
    """비전 검사 헤드: 카메라 + 링 조명."""
    a = Asm()
    x0 = _adapter(a, 6)
    a.add(box(26, 30, 18, 2, at=(x0 + 13, 0, 0)), DARK)
    for y in (-8, 8):
        a.add(cyl(4.2, 9, 24, 'x', at=(x0 + 26, y, 0)), STEEL)
        a.add(cyl(3.4, 0.6, 24, 'x', at=(x0 + 35, y, 0)), GLASS)
    a.add(ring(17, 12, 3, 32, 'x', at=(x0 + 30, 0, 0)), ALU)
    a.add(ring(16, 13, 0.6, 32, 'x', at=(x0 + 33, 0, 0)), 'M_LightWhite')
    a.add(box(8, 6, 6, 1, at=(x0 + 8, 0, 12)), ACCENT)
    return a


def tool_laser():
    """루프 레이저 브레이징 헤드."""
    a = Asm()
    x0 = _adapter(a, 6)
    a.add(box(18, 16, 46, 2, at=(x0 + 12, 0, 6)), DARK)                  # 광학 모듈
    a.add(box(16, 14, 16, 2, at=(x0 + 28, 0, -10)), ALU)
    a.add(lathe([(0, 0), (5, 0), (5, 8), (2.2, 22), (1.2, 26), (0, 26)], 20, 'x').apply_translation([x0 + 36, 0, -10]), STEEL)
    a.add(cyl(0.5, 14, 8, 'x', at=(x0 + 52, 0, -14)), COPPER)             # 와이어 노즐
    a.add(cyl(2.4, 10, 16, at=(x0 + 12, 0, 29)), STEEL)
    a.add(tube(spline([(x0 + 12, 0, 39), (x0 + 8, 0, 52), (x0 - 14, 0, 54)], 12), 1.4, 8), YELLOW)   # 광섬유
    a.add(tube(spline([(x0 + 30, 6, -2), (x0 + 24, 12, 22), (x0 - 10, 10, 34)], 12), 1.0, 8), HOSE)
    a.add(box(6, 18, 3, 0.5, at=(x0 + 40, 0, 2)), 'M_LaserGlass')
    return a


def tool_hemming():
    """롤러 헤밍 헤드."""
    a = Asm()
    x0 = _adapter(a, 8)
    a.add(box(26, 20, 20, 2, at=(x0 + 13, 0, 0)), ALU)
    a.add(box(10, 8, 30, 1.5, at=(x0 + 30, 0, -6)), STEEL)
    a.add(cyl(5, 6, 24, 'x', at=(x0 + 35, 0, -18)), STEEL)
    a.add(cyl(3.2, 5, 24, 'y', center=True, at=(x0 + 30, 0, 12)), STEEL)
    return a


TOOLS = {'SpotX': tool_spot_x, 'SpotC': tool_spot_c, 'Grip': tool_gripper, 'GripS': lambda: tool_gripper(42, 32),
         'Seal': tool_sealer, 'Vision': tool_vision, 'Laser': tool_laser, 'Hem': tool_hemming, 'Bolt': tool_bolt}

# 툴 끝점(TCP): 장착면 기준 위치. 접근 방향은 +X.
TCP = {'SpotX': (97.5, 0, 0), 'SpotC': (80.5, 0, -27), 'Grip': (70.5, 0, 0), 'GripS': (70.5, 0, 0), 'Seal': (68.5, 0, 0),
       'Vision': (88.5, 0, 0), 'Laser': (74.5, 0, -14), 'Hem': (51.5, 0, -18), 'Bolt': (77.5, 0, 0)}
HOME = (0, -35, 55, 0, 68, 0)       # 대기 자세 (툴을 아래로 내리고 몸 쪽으로 당긴다)


def robot(q, tool=None):
    """자세 q 로 조립한 로봇 한 대."""
    Ts, tool_T = chain(q)
    a = Asm()
    for fn, M in zip(PARTS, Ts):
        a.merge(fn(), M)
    a.merge(balancer((Ts[1] @ [*BAL0, 1])[:3], (Ts[2] @ [*BAL1, 1])[:3]))
    if tool:
        a.merge(TOOLS[tool](), tool_T)
        a.merge(dresspack(Ts, tool_T))
    return a


def robot_anim(tool=None):
    """영점 자세 로봇. 정점마다 링크 번호를 실어서 머티리얼이 관절을 돌린다."""
    Ts, tool_T = chain((0,) * 6)
    a = Asm()
    for i, fn in enumerate(PARTS):
        a.merge(tag(fn(), i))
    axis = BAL1 - BAL0
    ln2 = float(axis @ axis)
    a.merge(tag(balancer(BAL0, BAL1), 1, lambda v: ((v - BAL0) @ axis) / ln2))
    if tool:
        a.merge(tag(TOOLS[tool]().xf(tool_T), 6))
        x0, x1 = WX - 34.0, FLANGE + 6.0
        a.merge(tag(dresspack(Ts, tool_T), 3, lambda v: (v[:, 0] - x0) / (x1 - x0)))
    return a


# 작업 자세 (q1..q6, 도)
POSES = {
    'A': (0, 25, 20, 0, 40, 0),       # 정면 중단
    'B': (22, 38, 35, 20, 30, 10),    # 낮게 뻗음
    'C': (-25, 12, -8, -30, 55, -20), # 높게
    'D': (35, 30, 5, 60, -45, 30),    # 옆으로 틀어서
    'E': (-15, 48, 50, 0, -10, 0),    # 바닥 가까이
    'H': (0, -20, 40, 0, 50, 0),      # 대기
}
