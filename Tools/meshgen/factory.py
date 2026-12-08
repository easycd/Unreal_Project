"""차체공장 설비와 건물 부재. 단위 cm."""
import math

import numpy as np

from geo import (Asm, R, T, X, Y, Z, box, box0, cyl, extrude, hbeam, hull, lathe, mv,
                 ring, rot, sphere, spline, sqtube, tube)

GRAY, STEEL, DARK, YEL = 'M_EquipGray', 'M_Steel', 'M_RobotDark', 'M_SafetyYellow'
BLUE, CAB, SCREEN, ALU = 'M_JigBlue', 'M_CabinetGray', 'M_Screen', 'M_Aluminum'
RUBBER, RED, GREEN, WHITE = 'M_Rubber', 'M_LampRed', 'M_LampGreen', 'M_AgvBody'
STRUCT, WALL, ROOF, SKY = 'M_StructSteel', 'M_WallPanel', 'M_RoofPanel', 'M_Skylight'
GRATE, GALV, GLASS, LIGHT = 'M_Grating', 'M_Galvanized', 'M_Glass', 'M_LightWhite'


# ---------------------------------------------------------------- 로봇 주변

def riser(h=60):
    a = Asm()
    a.add(box0(104, 104, 3, 0.8), GRAY)
    a.add(box0(62, 62, h - 6, 2, at=(0, 0, 3)), GRAY)
    a.add(box0(88, 88, 3, 0.8, at=(0, 0, h - 3)), GRAY)
    for i in range(4):
        g = extrude([(0, 0), (18, 0), (0, min(30, h - 8))], 2, axis='y')
        g.apply_translation([31, -1, 3])
        a.add(rot(g, 90 * i, Z), GRAY)
    for sx in (-1, 1):
        for sy in (-1, 1):
            a.add(cyl(1.6, 5, 8, at=(sx * 45, sy * 45, 1)), STEEL)
    return a


def controller():
    """로봇 제어반."""
    a = Asm()
    a.add(box0(66, 58, 8, 0.5), DARK)
    a.add(box0(64, 56, 108, 1.2, at=(0, 0, 8)), CAB)
    a.add(box(1.2, 50, 96, 0.4, at=(32.4, 0, 62)), CAB)               # 도어
    a.add(box(1.5, 3, 14, 0.5, at=(33.6, 20, 64)), STEEL)             # 손잡이
    a.add(box(1.0, 22, 14, 0.3, at=(33.4, -6, 96)), SCREEN)
    a.add(cyl(2.6, 2.4, 16, 'x', at=(33, -20, 74)), RED)              # 비상정지
    a.add(cyl(3.2, 1.0, 16, 'x', at=(33, -20, 74)), YEL)
    a.add(box(18, 8, 26, 1.5, at=(-10, -32, 84)), DARK)               # 티치펜던트
    a.add(box(15, 1, 12, 0.3, at=(-10, -36.2, 88)), SCREEN)
    a.add(box(30, 30, 6, 1, at=(-10, 0, 119)), DARK)                  # 상부 인입구
    for i in range(7):
        a.add(box(0.8, 30, 1.2, 0, at=(-32.3, 0, 20 + i * 3)), DARK)  # 통풍구
    return a


def weld_timer():
    """용접 타이머 + 냉각수 매니폴드."""
    a = Asm()
    for sx in (-1, 1):
        a.add(sqtube(70, 4, 4).apply_translation([sx * 24, 0, 0]), GRAY)
    a.add(box0(56, 36, 78, 1.2, at=(0, 0, 70)), CAB)
    a.add(box(40, 1, 18, 0.3, at=(0, -18.3, 126)), SCREEN)
    for i, c in enumerate((RED, YEL, GREEN)):
        a.add(cyl(2, 1.6, 12, 'y', at=(-14 + i * 8, -19.6, 104)), c)
    a.add(box(44, 8, 10, 1, at=(0, -8, 40)), ALU)
    for i in range(4):
        a.add(cyl(1.6, 10, 10, at=(-15 + i * 10, -8, 45)), 'M_HoseBlue')
    return a


def tip_dresser():
    a = Asm()
    a.add(box0(36, 36, 2), GRAY)
    a.add(sqtube(108, 9, 9).apply_translation([0, 0, 2]), GRAY)
    a.add(box(34, 16, 14, 1.5, at=(14, 0, 116)), DARK)
    a.add(cyl(5, 16, 20, at=(26, 0, 108)), STEEL)
    a.add(box(16, 20, 10, 1, at=(-6, 0, 96)), YEL)                    # 칩 받이
    return a


def hmi_stand():
    """조작반 + 신호등."""
    a = Asm()
    a.add(box0(40, 40, 2), GRAY)
    a.add(sqtube(100, 8, 8).apply_translation([0, 0, 2]), GRAY)
    b = Asm()
    b.add(box(12, 54, 44, 1.5), CAB)
    b.add(box(0.8, 40, 24, 0.3, at=(6.2, 0, 6)), SCREEN)
    for i, c in enumerate((GREEN, RED, YEL, STEEL)):
        b.add(cyl(1.8, 1.6, 12, 'x', at=(6, -15 + i * 10, -14)), c)
    b.xf(R(-20, Y)).xf(T(2, 0, 124))
    a.merge(b)
    a.add(cyl(1.5, 30, 10, at=(-4, 20, 146)), STEEL)
    for i, c in enumerate((GREEN, YEL, RED)):
        a.add(cyl(3.2, 7, 16, at=(-4, 20, 176 + i * 7.4)), c)
    return a


def signal_tower():
    a = Asm()
    a.add(cyl(1.6, 40, 10), STEEL)
    for i, c in enumerate((GREEN, YEL, RED)):
        a.add(cyl(3.5, 8, 16, at=(0, 0, 40 + i * 8.4)), c)
    return a


# ---------------------------------------------------------------- 안전 펜스

def fence_panel(w=200, h=220, gap=15):
    """철망 펜스 한 칸. 원점은 왼쪽 기둥 바닥, +X 로 뻗는다."""
    a = Asm()
    a.add(sqtube(h, 6, 6).apply_translation([0, 0, 0]), YEL)
    a.add(box0(14, 14, 1, at=(0, 0, 0)), YEL)
    x0, x1, z0, z1 = 5, w - 5, gap, h - 4
    for z in (z0, z1):
        a.add(box(x1 - x0, 3, 3, 0, at=((x0 + x1) / 2, 0, z)), DARK)
    for x in (x0, x1):
        a.add(box(3, 3, z1 - z0, 0, at=(x, 0, (z0 + z1) / 2)), DARK)
    n = int((x1 - x0) / 6)
    for i in range(1, n):
        a.add(box(0.5, 0.5, z1 - z0, 0, at=(x0 + (x1 - x0) * i / n, 0, (z0 + z1) / 2)), DARK)
    n = int((z1 - z0) / 12)
    for i in range(1, n):
        a.add(box(x1 - x0, 0.5, 0.5, 0, at=((x0 + x1) / 2, 0.5, z0 + (z1 - z0) * i / n)), DARK)
    return a


def fence_post(h=220):
    a = Asm()
    a.add(sqtube(h, 6, 6), YEL)
    a.add(box0(14, 14, 1), YEL)
    return a


def fence_gate(w=120, h=220):
    """출입문: 인터록 스위치와 손잡이."""
    a = fence_panel(w, h)
    a.add(box(8, 6, 14, 1, at=(w - 8, -4, 110)), YEL)
    a.add(box(5, 5, 8, 0.6, at=(w - 8, -4, 122)), RED)
    a.add(box(2, 5, 16, 0.6, at=(w - 16, -4, 104)), STEEL)
    a.add(box(18, 2, 12, 0.3, at=(w / 2, -2, 170)), 'M_SignBlue')
    return a


# ---------------------------------------------------------------- 반송

def skid_conveyor(length=600):
    """스키드 롤러 컨베이어 한 구간. 롤러 윗면 z=50, 진행 방향 +X, 원점은 구간 중앙."""
    a = Asm()
    for s in (-1, 1):
        a.add(box(length, 6, 16, 1, at=(0, s * 62, 40)), GRAY)
        a.add(box(length, 14, 1.5, 0, at=(0, s * 62, 49)), YEL)
        for x in np.arange(-length / 2 + 60, length / 2, 120):
            a.add(sqtube(34, 8, 8).apply_translation([x, s * 62, 0]), GRAY)
            a.add(box0(18, 18, 1.5, at=(x, s * 62, 0)), GRAY)
    for x in np.arange(-length / 2 + 30, length / 2, 60):
        for s in (-1, 1):
            a.add(cyl(6.5, 14, 20, 'y', center=True, bevel=0.6, at=(x, s * 50, 43.5)), STEEL)
        a.add(cyl(1.6, 100, 8, 'y', center=True, at=(x, 0, 43.5)), DARK)
    a.add(box(28, 20, 22, 2, at=(length / 2 - 60, -80, 36)), 'M_RobotAccent')   # 구동 모터
    a.add(cyl(8, 22, 20, 'x', at=(length / 2 - 74, -80, 36)), DARK)
    for x in (-length / 4, length / 4):
        a.add(box(100, 110, 4, 1, at=(x, 0, 30)), GRAY)
    return a


def skid():
    """차체 스키드. 차체는 스키드 원점에서 z=+42 에 올린다."""
    a = Asm()
    for s in (-1, 1):
        a.add(box(520, 10, 8, 1.5, at=(0, s * 50, 4)), YEL)
        a.add(extrude([(0, 0), (22, 0), (10, 8), (0, 8)], 10, axis='y').apply_translation([260, s * 50 - 5, 0]), YEL)
    for x in (-200, -70, 70, 200):
        a.add(box(10, 100, 6, 1, at=(x, 0, 5)), YEL)
    for x in (-160, 130):
        for s in (-1, 1):
            a.add(sqtube(32, 8, 8).apply_translation([x, s * 62, 8]), YEL)
            a.add(box(16, 30, 6, 1, at=(x, s * 56, 11)), YEL)
            a.add(cyl(2.2, 6, 12, at=(x, s * 62, 40)), STEEL)
            a.add(box(14, 14, 2, 0.4, at=(x, s * 62, 40)), STEEL)
    return a


def clamp_unit(h=90):
    """지그 클램프 유닛: 포스트 + 공압 실린더 + 클램프 암."""
    a = Asm()
    a.add(box0(22, 22, 2), BLUE)
    a.add(sqtube(h - 22, 10, 10).apply_translation([0, 0, 2]), BLUE)
    a.add(box(12, 9, 24, 1, at=(0, 0, h - 10)), ALU)
    a.add(cyl(3.5, 20, 14, at=(-9, 0, h - 34)), ALU)                  # 실린더
    a.add(box(22, 5, 5, 0.8, at=(8, 0, h + 1)), YEL)                  # 암
    a.add(box(5, 5, 4, 0.5, at=(17, 0, h - 3.5)), STEEL)
    a.add(box(8, 6, 4, 0.5, at=(15, 0, h - 8)), STEEL)                # 받침
    a.add(tube(spline([(-9, 3, h - 30), (-14, 6, h - 46), (-6, 6, 4)], 10), 0.6, 6), 'M_HoseBlue')
    return a


def locate_pin(h=90):
    a = Asm()
    a.add(box0(18, 18, 2), BLUE)
    a.add(sqtube(h - 12, 8, 8).apply_translation([0, 0, 2]), BLUE)
    a.add(cyl(4, 6, 14, at=(0, 0, h - 10)), ALU)
    a.add(lathe([(0, 0), (1.8, 0), (1.8, 4), (0.6, 7), (0, 7)], 12).apply_translation([0, 0, h - 4]), STEEL)
    return a


def jig_station(length=540, width=230):
    """용접 스테이션 지그: 베이스 프레임과 클램프 유닛. 원점은 중앙 바닥."""
    a = Asm()
    for s in (-1, 1):
        a.add(box(length, 16, 20, 2, at=(0, s * (width / 2 - 8), 12)), BLUE)
    for x in np.linspace(-length / 2 + 10, length / 2 - 10, 5):
        a.add(box(16, width - 30, 16, 2, at=(x, 0, 12)), BLUE)
    for x in np.linspace(-length / 2 + 20, length / 2 - 20, 4):
        for s in (-1, 1):
            a.add(box0(26, 26, 2, at=(x, s * (width / 2 - 8), 0)), GRAY)
    xs = np.linspace(-length / 2 + 45, length / 2 - 45, 5)
    for i, x in enumerate(xs):
        for s in (-1, 1):
            u = clamp_unit(86 + (i % 2) * 14)
            u.xf(R(-90 * s, Z)).xf(T(x, s * (width / 2 - 14), 22))
            a.merge(u)
    for x, y in ((-150, 0), (150, 0), (0, 40), (0, -40)):
        a.merge(locate_pin(64).xf(T(x, y, 20)))
    return a


def framing_gate(length=620, height=330):
    """메인벅 게이트 한쪽. 원점은 게이트 바닥 중앙, 차체는 +Y 쪽."""
    a = Asm()
    a.add(box(length + 60, 60, 14, 2, at=(0, -20, 7)), GRAY)               # 슬라이드 베이스
    for s in (-1, 1):
        a.add(box(length + 60, 6, 5, 0.8, at=(0, -20 + s * 22, 16)), STEEL)
    for x in (-length / 2, 0, length / 2):
        a.add(sqtube(height - 16, 22, 22).apply_translation([x, -20, 16]), BLUE)
        g = extrude([(0, 0), (50, 0), (0, 80)], 3, axis='y').apply_transform(R(90, Z))
        a.add(g.apply_translation([x, -31, 16]), BLUE)
    for z in (70, 150, 230, height - 8):
        a.add(box(length + 22, 16, 16, 2, at=(0, -20, z)), BLUE)
    for i, x in enumerate(np.linspace(-length / 2 + 50, length / 2 - 50, 7)):   # 클램프 암
        for z in (70, 150, 230):
            if (i + z // 80) % 2:
                continue
            a.add(box(10, 46, 10, 1.5, at=(x, 8, z)), ALU)
            a.add(box(12, 8, 16, 1, at=(x, 34, z)), ALU)
            a.add(box(5, 16, 4, 0.6, at=(x, 44, z + 6)), YEL)
            a.add(cyl(3.2, 18, 12, 'y', at=(x, -8, z + 9)), ALU)
    a.add(box(40, 30, 40, 3, at=(length / 2 + 10, -52, 36)), 'M_RobotAccent')   # 구동부
    return a


def lifter(height=480):
    """드롭 리프터: 2주식 승강 프레임과 캐리지."""
    a = Asm()
    for s in (-1, 1):
        a.add(hbeam(height, 30, 30).apply_translation([0, s * 150, 0]), YEL)
        a.add(box0(60, 60, 3, at=(0, s * 150, 0)), YEL)
        a.add(box(20, 14, height - 60, 1, at=(-22, s * 150, height / 2)), DARK)   # 체인 커버
    a.add(hbeam(300, 30, 30, axis='y').apply_translation([0, -150, height - 15]), YEL)
    a.add(box(60, 50, 44, 3, at=(0, 0, height + 22)), 'M_RobotAccent')
    for s in (-1, 1):
        a.add(box(560, 12, 16, 2, at=(40, s * 62, 120)), GRAY)                    # 캐리지 포크
        a.add(box(20, 76, 30, 2, at=(-8, s * 106, 124)), GRAY)
    return a


# ---------------------------------------------------------------- 작업대, 계단

def platform(length=600, width=300, h=450):
    """제어반을 올리는 상부 작업대. 원점은 평면 중앙 바닥."""
    a = Asm()
    a.add(box(length, width, 5, 0, at=(0, 0, h - 2.5)), GRATE)
    for s in (-1, 1):
        a.add(hbeam(length, 25, 12, axis='x').apply_translation([-length / 2, s * (width / 2 - 8), h - 17.5]), STRUCT)
        a.add(box(length, 1, 12, 0, at=(0, s * width / 2, h + 6)), YEL)           # 킥플레이트
        for z in (h + 55, h + 110):
            a.add(cyl(2.2, length, 10, 'x', center=True, at=(0, s * width / 2, z)), YEL)
        for x in np.linspace(-length / 2, length / 2, 5):
            a.add(cyl(2.2, 110, 10, at=(x, s * width / 2, h)), YEL)
    for x in np.linspace(-length / 2 + 6, length / 2 - 6, 4):
        a.add(hbeam(width - 20, 20, 10, axis='y').apply_translation([x, -width / 2 + 10, h - 15]), STRUCT)
    for x in (-length / 2 + 15, length / 2 - 15):
        for s in (-1, 1):
            a.add(sqtube(h - 30, 15, 15).apply_translation([x, s * (width / 2 - 8), 0]), STRUCT)
            a.add(box0(34, 34, 2, at=(x, s * (width / 2 - 8), 0)), STRUCT)
    return a


def stairs(h=450, width=90):
    """작업대용 계단. 아래 끝이 원점, +X 로 올라간다."""
    a = Asm()
    run = h * 1.15
    n = int(h / 20)
    ang = math.degrees(math.atan2(h, run))
    ln = math.hypot(h, run)
    for s in (-1, 1):
        a.add(rot(box(ln, 3, 22, 0, at=(ln / 2, 0, 0)), -ang, Y).apply_translation([0, s * width / 2, 0]), STRUCT)
        a.add(rot(cyl(2.2, ln, 10, 'x'), -ang, Y).apply_translation([0, s * width / 2, 100]), YEL)
        for t in np.linspace(0, 1, 5):
            a.add(cyl(2.0, 100, 8, at=(run * t, s * width / 2, h * t)), YEL)
    for i in range(1, n + 1):
        a.add(box(26, width, 3, 0, at=(run * i / n - 6, 0, h * i / n)), GRATE)
    return a


# ---------------------------------------------------------------- 건물

def column(h=1400):
    a = Asm()
    a.add(box0(70, 70, 4), STRUCT)
    a.add(hbeam(h - 4, 45, 40, 1.6, 2.6).apply_translation([0, 0, 4]), STRUCT)
    for sx in (-1, 1):
        for sy in (-1, 1):
            a.add(cyl(2, 7, 8, at=(sx * 27, sy * 27, 2)), STEEL)
    g = Asm()                                                           # 충돌 방지 가드
    for sx in (-1, 1):
        for sy in (-1, 1):
            g.add(cyl(4.5, 100, 12, at=(sx * 42, sy * 42, 0)), YEL)
    for z in (50, 96):
        for s in (-1, 1):
            g.add(cyl(3.5, 84, 10, 'x', center=True, at=(0, s * 42, z)), YEL)
            g.add(cyl(3.5, 84, 10, 'y', center=True, at=(s * 42, 0, z)), YEL)
    a.merge(g)
    a.add(box(1, 30, 40, 0, at=(23, 0, 300)), 'M_SignBlue')             # 기둥 번호판
    return a


def truss(span=2400, depth=220):
    """지붕 트러스. 원점은 한쪽 지점의 하현재 높이, +X 로 걸친다."""
    a = Asm()
    a.add(hbeam(span, 25, 25, 1.2, 1.8, axis='x').apply_translation([0, 0, 12.5]), STRUCT)
    a.add(hbeam(span, 25, 25, 1.2, 1.8, axis='x').apply_translation([0, 0, depth - 12.5]), STRUCT)
    n = 8
    for i in range(n):
        x0, x1 = span * i / n, span * (i + 1) / n
        a.add(sqtube(depth - 25, 10, 10).apply_translation([x0, 0, 12.5]), STRUCT)
        z0, z1 = (25, depth - 25) if i % 2 == 0 else (depth - 25, 25)
        ln = math.hypot(x1 - x0, z1 - z0)
        ang = math.degrees(math.atan2(z1 - z0, x1 - x0))
        a.add(rot(box(ln, 10, 10, 1, at=(ln / 2, 0, 0)), -ang, Y).apply_translation([x0, 0, z0]), STRUCT)
    a.add(sqtube(depth - 25, 10, 10).apply_translation([span, 0, 12.5]), STRUCT)
    return a


def purlin(length=2400):
    return Asm().add(hbeam(length, 20, 10, 0.8, 1.2, axis='y'), STRUCT)


def wall_panel(w=2400, h=1400):
    """외벽 한 경간. 하부 콘크리트 턱, 골 패널, 채광창 띠."""
    a = Asm()
    a.add(box(w, 30, 120, 0, at=(w / 2, 0, 60)), 'M_Concrete')
    a.add(box(w, 12, h - 120, 0, at=(w / 2, 0, 120 + (h - 120) / 2)), WALL)
    for x in np.arange(40, w, 80):
        a.add(box(8, 3, h - 130, 0, at=(x, -7, 125 + (h - 130) / 2)), WALL)
    a.add(box(w - 200, 4, 160, 0, at=(w / 2, -7, 900)), SKY)
    for x in np.arange(100, w - 99, 200):
        a.add(box(6, 6, 168, 0, at=(x, -8, 900)), STRUCT)
    return a


def roof_panel(w=2400, d=2400):
    """지붕 한 경간. 중앙에 천창."""
    a = Asm()
    sw = 300
    for y0, y1 in ((0, (d - sw) / 2), ((d + sw) / 2, d)):
        a.add(box(w, y1 - y0, 10, 0, at=(w / 2, (y0 + y1) / 2, 5)), ROOF)
    a.add(box(w - 100, sw, 4, 0, at=(w / 2, d / 2, 8)), SKY)
    for x in (0, w):
        a.add(box(50, sw, 10, 0, at=(min(max(x, 25), w - 25), d / 2, 5)), ROOF)
    return a


def dock_door(w=500, h=520):
    a = Asm()
    a.add(box(w + 40, 20, 30, 0, at=(0, 0, h + 15)), STRUCT)
    for s in (-1, 1):
        a.add(box(20, 20, h, 0, at=(s * (w / 2 + 10), 0, h / 2)), YEL)
    for i in range(int(h / 26)):
        a.add(box(w, 4, 24, 0.8, at=(0, 0, 13 + i * 26)), GALV)
    return a


def highbay_light():
    a = Asm()
    a.add(cyl(1.2, 60, 8, at=(0, 0, 14)), STEEL)
    a.add(lathe([(0, 14), (9, 14), (11, 10), (22, 2), (22, 0), (0, 0)], 24), DARK)
    a.add(cyl(19, 1.0, 24, at=(0, 0, -1.5)), LIGHT)
    return a


def linear_light(length=240):
    a = Asm()
    a.add(box(length, 14, 6, 1, at=(0, 0, 3)), DARK)
    a.add(box(length - 6, 10, 1, 0, at=(0, 0, -0.5)), LIGHT)
    return a


def cable_tray(length=600, width=50):
    a = Asm()
    for s in (-1, 1):
        a.add(box(length, 2, 10, 0, at=(0, s * width / 2, 5)), GALV)
    for x in np.arange(-length / 2 + 15, length / 2, 30):
        a.add(box(4, width, 2, 0, at=(x, 0, 2)), GALV)
    for i, y in enumerate(np.linspace(-width / 2 + 6, width / 2 - 6, 6)):
        a.add(cyl(2.0 + (i % 2) * 0.8, length, 8, 'x', center=True, at=(0, y, 5 + (i % 2))), RUBBER if i % 3 else 'M_CableOrange')
    for x in (-length / 2 + 40, length / 2 - 40):
        for s in (-1, 1):
            a.add(cyl(0.8, 150, 6, at=(x, s * (width / 2 + 3), 0)), STEEL)
        a.add(box(4, width + 12, 3, 0, at=(x, 0, -1.5)), GALV)
    return a


def duct(length=600, r=45):
    a = Asm()
    a.add(cyl(r, length, 28, 'x', center=True), GALV)
    for x in np.arange(-length / 2 + 2, length / 2 + 1, 149):
        a.add(ring(r + 2, r - 0.5, 4, 28, 'x', center=True, at=(x, 0, 0)), GALV)
    return a


def fume_hood():
    """스테이션 상부 흄 집진 후드."""
    a = Asm()
    a.add(lathe([(120, 0), (124, 0), (40, 70), (40, 160), (36, 160), (36, 68), (120, 0)], 4).apply_transform(R(45, Z)), GALV)
    return a


def andon_board(w=320, h=130):
    """현황판. 화면 면은 -Y 쪽."""
    a = Asm()
    a.add(box(w, 14, h, 2), DARK)
    a.add(box(w - 14, 1, h - 14, 0, at=(0, -7.2, 0)), 'M_AndonScreen')
    for s in (-1, 1):
        a.add(cyl(1.5, 160, 8, at=(s * (w / 2 - 30), 0, h / 2)), STEEL)
    return a


# ---------------------------------------------------------------- 물류

def agv():
    """부품 이송 AGV (저상형)."""
    a = Asm()
    body = extrude([(-85, -45), (75, -45), (90, -30), (90, 30), (75, 45), (-85, 45), (-92, 38), (-92, -38)], 26)
    a.add(mv(body, 0, 0, 5), WHITE)
    a.add(box(150, 80, 3, 1, at=(-5, 0, 32.5)), DARK)                   # 적재 상판
    a.add(extrude([(-87, -47), (77, -47), (92, -31), (92, 31), (77, 47), (-87, 47), (-94, 39), (-94, -39)], 5)
          .apply_translation([0, 0, 4]), RUBBER)                        # 범퍼
    a.add(cyl(7, 6, 20, at=(78, 0, 31)), DARK)                          # 라이다
    a.add(cyl(6, 2, 20, at=(78, 0, 37)), 'M_Lens')
    for s in (-1, 1):
        a.add(box(120, 1, 3, 0, at=(-5, s * 45.3, 22)), 'M_LightBlue')  # 상태등
        a.add(cyl(9, 6, 16, 'y', center=True, at=(0, s * 40, 9)), RUBBER)
    a.add(cyl(2.5, 3, 12, at=(-78, 30, 31)), RED)
    return a


def part_rack(n=8):
    """판넬 운반 대차. 프레스 판넬을 세워 싣는다. n=0 이면 빈 대차."""
    a = Asm()
    L, W, H = 240, 120, 170
    for sx in (-1, 1):
        for sy in (-1, 1):
            a.add(sqtube(H, 6, 6).apply_translation([sx * (L / 2 - 3), sy * (W / 2 - 3), 16]), 'M_RackBlue')
            a.add(cyl(7, 5, 14, 'y', center=True, at=(sx * (L / 2 - 14), sy * (W / 2 - 8), 7)), RUBBER)
    for z in (19, H + 13):
        for s in (-1, 1):
            a.add(box(L, 6, 6, 0.8, at=(0, s * (W / 2 - 3), z)), 'M_RackBlue')
            a.add(box(6, W, 6, 0.8, at=(s * (L / 2 - 3), 0, z)), 'M_RackBlue')
    a.add(box(L - 8, W - 8, 2, 0, at=(0, 0, 21)), GALV)
    for i in range(n):
        x = -L / 2 + 22 + i * (L - 44) / max(n - 1, 1)
        a.add(rot(box(3, W - 20, H - 30, 1), 6, Y).apply_translation([x, 0, 22 + (H - 30) / 2]), 'M_BodySteel')
        a.add(box(2, 4, 8, 0, at=(x - 6, 0, H + 6)), RUBBER)
    return a


def pallet_box():
    """소물 부품 철제 팔레트."""
    a = Asm()
    for s in (-1, 0, 1):
        a.add(box(110, 10, 10, 0, at=(0, s * 45, 5)), 'M_RackBlue')
    a.add(box(110, 100, 3, 0, at=(0, 0, 11.5)), 'M_RackBlue')
    for s in (-1, 1):
        a.add(box(110, 2, 60, 0, at=(0, s * 49, 43)), 'M_RackBlue')
        a.add(box(2, 100, 60, 0, at=(s * 54, 0, 43)), 'M_RackBlue')
    a.add(box(104, 94, 40, 0, at=(0, 0, 33)), 'M_BodySteelDark')
    return a


def ems_rail(length=600):
    """천장 반송 레일 (EMS). 원점은 레일 중앙."""
    a = Asm()
    a.add(hbeam(length, 24, 12, 1, 1.6, axis='x').apply_translation([-length / 2, 0, 0]), YEL)
    for x in (-length / 2 + 50, length / 2 - 50):
        a.add(sqtube(120, 8, 8).apply_translation([x, 0, 12]), STRUCT)
    return a


def ems_carrier():
    """EMS 행거. 사이드 판넬을 매달아 옮긴다."""
    a = Asm()
    a.add(box(60, 20, 18, 2, at=(0, 0, -4)), 'M_RobotAccent')
    for x in (-20, 20):
        a.add(cyl(5, 6, 14, 'y', center=True, at=(x, 0, 12)), DARK)
    a.add(sqtube(150, 8, 8).apply_translation([0, 0, -163]), YEL)
    a.add(box(360, 8, 8, 1, at=(0, 0, -165)), YEL)
    for x in (-150, 0, 150):
        a.add(box(6, 6, 40, 1, at=(x, 0, -188)), YEL)
        a.add(box(10, 14, 5, 1, at=(x, 4, -208)), ALU)
    return a


LIFT_SIZES = [(50, 130), (50, 220), (50, 300), (50, 500), (130, 160), (180, 200), (180, 260), (230, 200)]


def lift_frame(rx=130, ly=160, mast=480):
    """드롭 리프터의 승강 프레임. 원점은 부품이 얹히는 윗면 중앙, X 가 앞뒤, Y 가 좌우. 마스트는 좌우 끝에서 위로 선다."""
    a = Asm()
    for s in (-1, 1):
        a.add(box(rx, 6, 8, 1, at=(0, s * (ly / 2 - 3), -6)), YEL)
        a.add(box(6, ly, 8, 1, at=(s * (rx / 2 - 3), 0, -6)), YEL)
        a.add(sqtube(mast, 10, 10).apply_translation([0, s * (ly / 2 + 8), -10]), YEL)
        a.add(box(max(rx, 40), 12, 14, 1.5, at=(0, s * (ly / 2 + 8), -6)), GRAY)
        a.add(box(5, 5, 46, 0.8, at=(0, s * (ly / 2 - 3), 21)), GRAY)                 # 부품 가이드
        a.add(box(9, 4, 9, 0.8, at=(0, s * (ly / 2 - 7), 40)), RUBBER)
    for y in np.linspace(-ly / 2, ly / 2, max(3, int(ly / 55) + 1))[1:-1]:
        a.add(box(rx - 8, 5, 6, 0.8, at=(0, y, -6)), YEL)
        for s in (-1, 1):
            a.add(box(8, 8, 2, 0.5, at=(s * (rx / 2 - 10), y, -1)), RUBBER)
    a.add(box(10, ly + 26, 10, 1.5, at=(0, 0, mast - 15)), YEL)
    return a


def _face(w, h, y, flip):
    """텍스처를 올리는 사각 면. flip 이면 +Y 쪽을 향한다."""
    m = box(w, 0.2, h, 0, at=(0, y, 0))
    u = (m.vertices[:, 0] / w + 0.5) if flip else (0.5 - m.vertices[:, 0] / w)
    m.metadata['uv'] = np.c_[u, m.vertices[:, 2] / h + 0.5]
    return m


def sign_board(w=400, h=100, rod=260):
    """공정 표지판. 양면에 글자가 들어가고 천장에서 내려 단다. 원점은 판 중앙."""
    a = Asm()
    a.add(box(w + 8, 8, h + 8, 1.5), DARK)
    a.add(_face(w, h, -4.15, False), 'M_SignFace')
    a.add(_face(w, h, 4.15, True), 'M_SignFace')
    for s in (-1, 1):
        a.add(cyl(1.8, rod, 8, at=(s * (w / 2 - 40), 0, h / 2 + 4)), STEEL)
        a.add(box(12, 10, 4, 0.8, at=(s * (w / 2 - 40), 0, h / 2 + 5)), STEEL)
    return a


def andon_face(w=306, h=116):
    """현황판 화면 위에 덧대는 글자 면. 표지판과 같은 아틀라스를 쓴다."""
    a = Asm()
    a.add(_face(w, h, -7.9, False), 'M_SignFace')
    return a


def unit_box(mat):
    """1m 정육면체 (바닥 중심 기준). 바닥, 라인 표시, 간단한 벽체에 스케일해서 쓴다."""
    return Asm().add(box0(100, 100, 100), mat)
