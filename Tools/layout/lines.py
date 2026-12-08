"""3~5단계: 라인별 스테이션, 셀, 반송 설비 배치."""
import random

from core import Layout

PITCH = 6.0            # 스테이션 간격 (m)
D_ROBOT, D_PLAT, D_FENCE = 2.55, 5.2, 7.8
Z_SKID, Z_BODY = 0.50, 0.92
POSES = {'SpotX': 'ABCD', 'SpotC': 'ABE', 'Grip': 'ACH', 'Seal': 'BE', 'Vision': 'AC', 'Laser': 'AB', 'Hem': 'BE'}


class Plant(Layout):
    def __init__(self, seed=7):
        super().__init__()
        self.rng = random.Random(seed)
        self.robots = {}

    def robot(self, zone, tool, x, y, yaw, folder, z=0.6, riser=True, pose=None):
        pose = pose or self.rng.choice(POSES[tool])
        if riser and z > 0:
            self.put('Riser_60' if z <= 0.6 else 'Riser_120', x, y, 0, yaw, folder)
        self.put('Robot_%s_%s' % (tool, pose), x, y, z, yaw, folder)
        self.robots[zone] = self.robots.get(zone, 0) + 1

    def fence_run(self, x0, x1, y, folder, gates=()):
        """X 방향 펜스. gates 는 출입문을 둘 x 위치 목록."""
        gates = [x0 + 2 * round((g - x0) / 2) for g in gates]
        x = x0
        while x < x1 - 0.01:
            if any(abs(x - g) < 0.01 for g in gates):
                self.put('FenceGate', x, y, 0, 0, folder)
                self.put('Fence_100', x + 1, y, 0, 0, folder)
            elif x1 - x >= 2:
                self.put('Fence_200', x, y, 0, 0, folder)
            else:
                self.put('Fence_100', x, y, 0, 0, folder)
                x -= 1
            x += 2
        self.put('FencePost', x1, y, 0, 0, folder)

    def fence_cross(self, x, y0, y1, folder, gap=None):
        """Y 방향 펜스. gap=(a, b) 구간은 비워 둔다 (컨베이어 통과)."""
        y = y0
        while y < y1 - 0.01:
            if not (gap and gap[0] - 0.01 <= y < gap[1] - 0.01):
                self.put('Fence_200', x, y, 0, 90, folder)
            y += 2
        self.put('FencePost', x, y1, 0, 0, folder)

    def station(self, zone, x, y, folder, body=None, robots=(), plat=True, hmi=True, conveyor=True, z_robot=0.6,
                d_robot=D_ROBOT, timers=True, upper=()):
        """이송 라인의 스테이션 하나. robots 는 (dx, side, tool) 목록, side 는 -1(남)/+1(북).
        upper 는 작업대 위에 올리는 로봇으로 형식은 같다."""
        if conveyor:
            self.put('SkidConveyor_600', x, y, 0, 0, folder)
            if body:
                self.put('Skid', x, y, Z_SKID, 0, folder)
        if body:
            self.put(body, x, y, Z_BODY, 0, folder)
        for side in (-1, 1):
            mine = [r for r in robots if r[1] == side]
            if plat and mine:
                self.put('Platform_600', x, y + side * D_PLAT, 0, 0, folder)
            for i, (dx, _, tool) in enumerate(mine):
                yaw = 90 if side < 0 else -90
                self.robot(zone, tool, x + dx, y + side * d_robot, yaw, folder, z_robot)
                cz = 4.5 if plat else 0
                cy = y + side * (D_PLAT + 0.6 if plat else D_FENCE - 1.0)
                self.put('Controller', x + dx, cy, cz, yaw, folder)
                if tool.startswith('Spot'):
                    if timers:
                        self.put('WeldTimer', x + dx + 0.9, cy + side * 0.2, cz, -yaw, folder)
                    if i % 2 == 0:
                        self.put('TipDresser', x + dx + 0.95, y + side * (d_robot + 0.8), 0, yaw, folder)
        for dx, side, tool in upper:
            yaw = 90 if side < 0 else -90
            self.robot(zone, tool, x + dx, y + side * 4.35, yaw, folder, 4.5, riser=False, pose='E' if tool == 'SpotC' else None)
            self.put('Controller', x + dx / 2, y + side * (D_PLAT + 0.6), 4.5, yaw, folder)
        if hmi:
            self.put('HmiStand', x - 2.2, y - D_FENCE - 0.6, 0, 90, folder)

    def line(self, zone, name, x0, y, specs, body, direction=1, xs=None, extra=None):
        """스테이션을 PITCH 간격으로 늘어놓고 양쪽에 펜스를 친다. specs 는 스테이션별 로봇 구성.
        xs 로 위치를 직접 줄 수 있고, extra 는 스테이션 번호별 station() 추가 인자."""
        n = len(specs)
        xs = xs or [x0 + direction * PITCH * i for i in range(n)]
        for i, (x, sp) in enumerate(zip(xs, specs)):
            b = body[i] if isinstance(body, (list, tuple)) else body
            self.station(zone, x, y, '%s/ST%02d' % (name, i + 1), b, sp, hmi=(i % 2 == 0), **((extra or {}).get(i, {})))
            if i % 4 == 1:
                self.put('Stairs_450', x - 2.6, y - D_FENCE + 0.55, 0, 0, '%s/Stairs' % name)
                self.put('AndonBoard', x, y - D_FENCE, 5.6, 0, '%s/Andon' % name)
        a, b = min(xs) - PITCH / 2, max(xs) + PITCH / 2
        self.span = (a, b)
        gates = [x + 1 for i, x in enumerate(xs) if i % 3 == 0]
        self.fence_run(a, b, y - D_FENCE, name + '/Fence', gates)
        self.fence_run(a, b, y + D_FENCE, name + '/Fence', [g for g in gates[1::2]])
        for x in (a, b):
            self.fence_cross(x, y - D_FENCE, y + D_FENCE - 0.2, name + '/Fence', gap=(y - 1.8, y + 1.8))
        return xs

    def cell(self, zone, x, y, folder, part, tools, jig='JigStation', z_part=0.95, half=5.0):
        """독립 용접 셀: 지그 + 둘러선 로봇 + 사방 펜스."""
        self.put(jig, x, y, 0, 0, folder)
        self.put(part, x, y, z_part, 0, folder)
        n = len(tools)
        per = (n + 1) // 2
        for i, tool in enumerate(tools):
            side = -1 if i < per else 1
            k = i if i < per else i - per
            cnt = per if i < per else n - per
            dx = (k - (cnt - 1) / 2) * 1.9
            yaw = 90 if side < 0 else -90
            self.robot(zone, tool, x + dx, y + side * 2.5, yaw, folder, 0.6)
            self.put('Controller', x - half + 0.9 + i * 1.1, y + half + 0.9, 0, -90, folder)
            if tool.startswith('Spot') and i % 2 == 0:
                self.put('TipDresser', x + dx + 0.95, y + side * 3.3, 0, yaw, folder)
        self.fence_run(x - half, x + half, y - half, folder, [x - 1])
        self.fence_run(x - half, x + half, y + half, folder)
        self.fence_cross(x - half, y - half, y + half - 0.2, folder)
        self.fence_cross(x + half, y - half, y + half - 0.2, folder)
        self.put('HmiStand', x - 2.4, y - half - 0.6, 0, 90, folder)
        self.put('PartRack', x + 2.6, y - half - 1.2, 0, 0, folder)
        self.put('SignalTower', x - half, y - half, 2.2, 0, folder)


W6 = [(-1.9, -1, 'SpotX'), (0, -1, 'SpotC'), (1.9, -1, 'SpotX'), (-1.9, 1, 'SpotC'), (0, 1, 'SpotX'), (1.9, 1, 'SpotC')]
W4 = [(-1.3, -1, 'SpotX'), (1.3, -1, 'SpotC'), (-1.3, 1, 'SpotC'), (1.3, 1, 'SpotX')]
G2 = [(0, -1, 'Grip'), (0, 1, 'Grip')]
G4 = [(-1.5, -1, 'Grip'), (1.5, -1, 'Grip'), (-1.5, 1, 'Grip'), (1.5, 1, 'Grip')]
S4 = [(-1.3, -1, 'Seal'), (1.3, -1, 'Seal'), (-1.3, 1, 'Seal'), (1.3, 1, 'Seal')]
V2 = [(0, -1, 'Vision'), (0, 1, 'Vision')]
V4 = [(-1.3, -1, 'Vision'), (1.3, -1, 'Vision'), (-1.3, 1, 'Vision'), (1.3, 1, 'Vision')]


def floor_side():
    """3단계: 플로어 라인(150대)과 사이드 라인 LH/RH(각 75대)."""
    P = Plant()
    # 플로어 서브 셀: 프런트 엔드 6셀, 센터 플로어 2셀, 리어 플로어 5셀
    six = ['SpotX', 'SpotC', 'SpotX', 'SpotC', 'SpotX', 'Grip']
    for i in range(6):
        P.cell('Floor', 28 + i * 12, 60, 'Floor/FrontEnd/Cell%d' % (i + 1), 'Body_FrontEnd', six, z_part=0.9)
    for i in range(2):
        P.cell('Floor', 28 + i * 12, 108, 'Floor/CenterFloor/Cell%d' % (i + 1), 'Body_CenterFloor', six, z_part=1.0)
    for i in range(5):
        P.cell('Floor', 64 + i * 12, 108, 'Floor/RearFloor/Cell%d' % (i + 1), 'Body_RearFloor', six, z_part=1.0)
    # 플로어 메인: 투입 2, 용접 10, 실러 1, 용접 1(4대), 검사 1
    specs = [G2, G4] + [W6] * 10 + [S4, W4, V2]
    xs = P.line('Floor', 'Floor/Main', 66, 84, specs, 'Body_Floor')
    for x in range(21, 63, 6):                        # 투입 전 컨베이어
        P.put('SkidConveyor_600', x, 84, 0, 0, 'Floor/Main/Infeed')
    # 사이드 라인
    for zone, y, part in (('SideRH', 36, 'Body_SideRH'), ('SideLH', 132, 'Body_SideLH')):
        for i in range(4):
            P.cell(zone, 28 + i * 12, y, '%s/Sub/Cell%d' % (zone, i + 1), part, six, jig='JigSmall', z_part=1.0)
        specs = [G2] + [W6] * 7 + [W4, G2 + [(1.9, -1, 'Grip')]]
        xs = P.line(zone, zone + '/Main', 81, y, specs, part)
        # 사이드 컴플리트를 메인벅으로 넘기는 EMS
        ex = xs[-1] + 3
        P.put('Lifter', ex + 1, y, 0, 0, zone + '/EMS')
        for x in range(int(ex) + 6, 187, 6):
            P.put('EmsRail_600', x, y, 6.2, 0, zone + '/EMS')
        s = 1 if y < 84 else -1
        for k in range(1, 8):
            yy = y + s * (k * 6 - 3)
            if abs(yy - 84) > 5:
                P.put('EmsRail_600', 186, yy, 6.2, 90, zone + '/EMS')
        for x in (ex + 9, ex + 21, ex + 33):
            P.put('EmsCarrier', x, y, 6.2, 0, zone + '/EMS')
            P.put(part, x, y, 2.45, 0, zone + '/EMS')
    return P


G6 = [(-1.9, -1, 'Grip'), (0, -1, 'Grip'), (1.9, -1, 'Grip'), (-1.9, 1, 'Grip'), (0, 1, 'Grip'), (1.9, 1, 'Grip')]
L4 = [(-1.3, -1, 'Laser'), (1.3, -1, 'Laser'), (-1.3, 1, 'Laser'), (1.3, 1, 'Laser')]
UP4 = [(-1.9, -1, 'SpotC'), (1.9, -1, 'SpotC'), (-1.9, 1, 'SpotC'), (1.9, 1, 'SpotC')]


def body_build():
    """4단계: 바디빌드 라인. 사이드 세팅, 메인벅 2기, 리스폿, 루프 로딩과 레이저 브레이징."""
    P = Plant(seed=11)
    Y = 84
    # 플로어 컴플리트를 통로 위로 넘기는 EMS
    P.put('Lifter', 155.5, Y, 0, 0, 'BodyBuild/FloorTransfer')
    P.put('Lifter', 180.5, Y, 0, 180, 'BodyBuild/FloorTransfer')
    for x in (159, 165, 171, 177):
        P.put('EmsRail_600', x, Y, 6.2, 0, 'BodyBuild/FloorTransfer')
    for x in (163, 173):
        P.put('EmsCarrier', x, Y, 6.2, 0, 'BodyBuild/FloorTransfer')
        P.put('Body_Floor', x, Y, 3.05, 0, 'BodyBuild/FloorTransfer')
    # 본선
    xs = [186, 192, 201, 210] + [219 + 6 * i for i in range(6)] + [255, 261, 267] + [273 + 6 * i for i in range(5)] + [303, 309]
    specs = [G6, W6, W6, W6] + [W6] * 6 + [G4, L4, L4] + [W6] * 5 + [S4, V4]
    body = ['Body_Floor'] + ['Body_Framed'] * 10 + ['Body_Roofed'] * 9
    buck = dict(d_robot=3.15, timers=False, upper=UP4)
    P.line('BodyBuild', 'BodyBuild/Main', 0, Y, specs, body, xs=xs, extra={2: buck, 3: buck})
    for i in (2, 3):                                  # 메인벅 게이트
        f = 'BodyBuild/Main/ST%02d' % (i + 1)
        P.put('FramingGate', xs[i], Y - 1.75, 0, 0, f)
        P.put('FramingGate', xs[i], Y + 1.75, 0, 180, f)
    for i in list(range(4, 10)) + list(range(13, 18)):  # 리스폿 흄 후드
        P.put('FumeHood', xs[i], Y, 4.6, 0, 'BodyBuild/Main/Hood')
        P.put('Duct_600', xs[i], Y, 6.4, 0, 'BodyBuild/Main/Hood')
    P.put('Lifter', 315.4, Y, 0, 0, 'BodyBuild/Main/Exit')
    # 루프 서브 셀과 공급 랙
    for i, x in enumerate((249, 261)):
        P.cell('BodyBuild', x, 65, 'BodyBuild/Roof/Cell%d' % (i + 1), 'Body_Roof', ['SpotC', 'SpotC', 'Seal', 'Grip'],
               jig='JigSmall', z_part=1.0)
    for x in (253.5, 256.5):
        P.put('PartRack', x, 73.4, 0, 0, 'BodyBuild/Roof')
    return P


STAGES = {'03_floor_side': floor_side, '04_body_build': body_build}

if __name__ == '__main__':
    import sys
    for name, fn in STAGES.items():
        if len(sys.argv) > 2 and sys.argv[2] not in name:
            continue
        P = fn()
        print(name, P.save(sys.argv[1] + '/' + name), P.robots, sum(P.robots.values()))
