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
        self.body_yaw = 0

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
                self.put('Skid', x, y, Z_SKID, self.body_yaw, folder)
        if body:
            self.put(body, x, y, Z_BODY, self.body_yaw, folder)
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
                ax = x + (3 if x % 24 == 0 else 0)          # 기둥 열과 겹치면 옆으로 비킨다
                self.put('AndonBoard', ax, y - D_FENCE, 5.6, 0, '%s/Andon' % name)
        a, b = min(xs) - PITCH / 2, max(xs) + PITCH / 2
        self.span = (a, b)
        gates = [x + 1 for i, x in enumerate(xs) if i % 3 == 0]
        self.fence_run(a, b, y - D_FENCE, name + '/Fence', gates)
        self.fence_run(a, b, y + D_FENCE, name + '/Fence', [g for g in gates[1::2]])
        for x in (a, b):
            self.fence_cross(x, y - D_FENCE, y + D_FENCE - 0.2, name + '/Fence', gap=(y - 1.8, y + 1.8))
        return xs

    def cell(self, zone, x, y, folder, part, tools, jig='JigStation', z_part=0.95, half=5.0, half_y=5.0, part_yaw=0):
        """독립 용접 셀: 지그 + 둘러선 로봇 + 사방 펜스."""
        self.put(jig, x, y, 0, 0, folder)
        self.put(part, x, y, z_part, part_yaw, folder)
        n = len(tools)
        per = (n + 1) // 2
        for i, tool in enumerate(tools):
            side = -1 if i < per else 1
            k = i if i < per else i - per
            cnt = per if i < per else n - per
            dx = (k - (cnt - 1) / 2) * 1.9
            yaw = 90 if side < 0 else -90
            self.robot(zone, tool, x + dx, y + side * 2.5, yaw, folder, 0.6)
            self.put('Controller', x - half + 0.9 + i * 1.1, y + half_y + 0.9, 0, -90, folder)
            if tool.startswith('Spot') and i % 2 == 0:
                self.put('TipDresser', x + dx + 0.95, y + side * 3.3, 0, yaw, folder)
        self.fence_run(x - half, x + half, y - half_y, folder, [x - 1])
        self.fence_run(x - half, x + half, y + half_y, folder)
        self.fence_cross(x - half, y - half_y, y + half_y - 0.2, folder)
        self.fence_cross(x + half, y - half_y, y + half_y - 0.2, folder)
        self.put('HmiStand', x - 2.4, y - half_y - 0.6, 0, 90, folder)
        self.put('PartRack', x + 2.6, y - half_y - 1.2, 0, 0, folder)
        self.put('SignalTower', x - half, y - half_y, 2.2, 0, folder)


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


H4 = [(-1.3, -1, 'Hem'), (1.3, -1, 'Hem'), (-1.3, 1, 'Hem'), (1.3, 1, 'Hem')]
AISLE_X = [(10, 12, 150), (172, 14, 154), (327, 12, 150)]          # (x, y0, y1) 남북 통로 중심선
AISLE_Y = [(12, 20, 320), (156, 20, 320), (50.2, 22, 160), (117.7, 22, 160), (50.2, 182, 316), (121.2, 182, 316)]


def moving_complete():
    """5단계: 무빙 파트 셀, 바디 컴플리트 라인, 품질실, 부품 창고, AGV."""
    P = Plant(seed=23)
    R = P.rng
    # ---- 무빙 파트 셀 8개 (도어 4, 후드, 테일게이트, 펜더 2)
    parts = [('Door_FrontLH', 0.0), ('Door_FrontRH', 0.0), ('Door_RearLH', 0.0), ('Door_RearRH', 0.0),
             ('Hood', 0.0), ('Tailgate', 0.0), ('FenderLH', 0.0), ('FenderRH', 0.0)]
    tools = ['Hem', 'Hem', 'Seal', 'SpotC', 'Grip', 'Hem', 'Hem', 'Seal', 'SpotC', 'Grip']
    for i, (part, yaw) in enumerate(parts):
        x = 190 + 14 * i
        P.cell('Moving', x, 105.5, 'Moving/Cell%d_%s' % (i + 1, part), part, tools, jig='JigSmall', z_part=1.0, half=6.0)
        P.put('PartRack', x - 2.6, 98.4, 0, 0, 'Moving/Cell%d_%s' % (i + 1, part))
    # ---- 바디빌드 → 컴플리트 EMS 횡이송
    Y = 132
    for y in range(87, 130, 6):
        P.put('EmsRail_600', 315.4, y, 6.2, 90, 'Complete/Transfer')
    for y in (99, 117):
        P.put('EmsCarrier', 315.4, y, 6.2, 90, 'Complete/Transfer')
        P.put('Body_Roofed', 315.4, y, 2.5, -90, 'Complete/Transfer')
    P.put('Lifter', 315.4, Y, 0, 180, 'Complete/Transfer')
    P.put('SkidConveyor_600', 312, Y, 0, 0, 'Complete/Transfer')
    # ---- 컴플리트 라인: 서쪽으로 흐른다
    P.body_yaw = 180
    specs = [G2, G4, G4, G4, G4, W4, H4, V4, V4, V2]
    body = ['Body_Roofed'] * 3 + ['Body_Complete'] * 7
    xs = P.line('Complete', 'Complete/Main', 306, Y, specs, body, direction=-1)
    for x in (xs[7], xs[8]):                          # 외관 검사 조명 터널
        for dy, z in ((-2.0, 3.0), (-1.2, 3.45), (0, 3.6), (1.2, 3.45), (2.0, 3.0)):
            for dx in (-1.3, 1.3):
                P.put('LinearLight', x + dx, Y + dy, z, 0, 'Complete/Main/LightTunnel')
    # 수정·피니시 구간 (사람 작업, 로봇 없음)
    for i in range(5):
        x = xs[-1] - 6 * (i + 1)
        P.station('Complete', x, Y, 'Complete/Finish/ST%02d' % (i + 1), 'Body_Complete', hmi=(i % 2 == 0))
        for dy in (-2.2, 2.2):
            P.put('LinearLight', x, Y + dy, 3.2, 0, 'Complete/Finish/Light')
            P.put('LinearLight', x + 2.6, Y + dy, 3.2, 0, 'Complete/Finish/Light')
        P.put('PalletBox', x + 1.5, Y - 3.4, 0, 0, 'Complete/Finish/ST%02d' % (i + 1))
    # 도장공장행 반출: 리프터로 올려 북쪽 벽으로
    x_out = xs[-1] - 6 * 6
    P.put('SkidConveyor_600', x_out, Y, 0, 0, 'Complete/Out')
    P.put('Skid', x_out, Y, Z_SKID, 180, 'Complete/Out')
    P.put('Lifter', x_out - 5.6, Y, 0, 180, 'Complete/Out')
    for y in range(135, 166, 6):
        P.put('EmsRail_600', x_out - 5.6, y, 6.2, 90, 'Complete/Out')
    for y in (141, 156):
        P.put('EmsCarrier', x_out - 5.6, y, 6.2, 90, 'Complete/Out')
        P.put('Body_Complete', x_out - 5.6, y, 2.5, 90, 'Complete/Out')
    P.body_yaw = 0
    # ---- 품질실 (CMM 2기)
    q = 'Quality/Room'
    x0, x1, y0, y1 = 262, 286, 22, 44
    P.box('FloorBlue', x0, y0, x1, y1, 0.02, 0.01, q)
    for (ax, ay, bx, by) in ((x0, y0, x1, y0 + 0.12), (x0, y1 - 0.12, 271, y1), (275, y1 - 0.12, x1, y1),
                             (x0, y0, x0 + 0.12, y1), (x1 - 0.12, y0, x1, y1)):
        P.box('WallPanel', ax, ay, bx, by, 0, 1.0, q)
        P.box('Glass', ax, ay, bx, by, 1.0, 3.0, q)
        P.box('WallPanel', ax, ay, bx, by, 4.0, 0.8, q)
    P.box('WallPanel', 271, y1 - 0.12, 275, y1, 2.6, 2.2, q)             # 출입구 상부
    P.box('WallPanel', x0 - 0.2, y0 - 0.2, x1 + 0.2, y1 + 0.2, 4.8, 0.2, q)
    for cx in (x0, x1):
        for cy in (y0, y1):
            P.box('EquipGray', cx - 0.15, cy - 0.15, cx + 0.15, cy + 0.15, 0, 4.8, q)
    for i, cx in enumerate((268, 280)):
        c = 'Quality/CMM%d' % (i + 1)
        P.box('EquipGray', cx - 3.6, 31.3, cx + 3.6, 34.7, 0, 0.45, c)   # 정반
        P.put('Body_Complete', cx, 33, 0.62, 0, c)
        for sy in (-1.95, 1.95):                                          # 브리지 기둥
            P.box('LineWhite', cx + 0.9, 33 + sy - 0.2, cx + 1.4, 33 + sy + 0.2, 0, 3.35, c)
        P.box('LineWhite', cx + 0.85, 30.8, cx + 1.45, 35.2, 3.35, 0.5, c)   # 브리지 빔
        P.box('EquipGray', cx + 0.55, 32.3, cx + 0.85, 32.6, 2.3, 1.5, c)    # 측정 축
        P.put('HmiStand', cx - 2.5, 29.8, 0, 90, c)
        P.put('LinearLight', cx, 33, 4.7, 0, c)
        P.put('LinearLight', cx, 36.5, 4.7, 0, c)
        P.put('LinearLight', cx, 29.5, 4.7, 0, c)
    for x in (264.5, 267, 281, 283.5):
        P.put('Controller', x, 42.8, 0, -90, q)
    P.put('AndonBoard', 273, y1 + 0.3, 3.9, 180, q)
    # ---- 부품 창고 (프레스 판넬 랙과 팔레트)
    for r, y in enumerate((26.5, 29.3, 34.5, 37.3, 42.5, 45.3)):
        for k in range(19):
            x = 186 + 3.6 * k
            if R.random() < 0.9:
                P.put('PartRack', x, y, 0, 0, 'Logistics/Supermarket/Row%d' % (r + 1))
    for k in range(10):                                 # 정비 구역 팔레트
        for j in range(3):
            x, y = 292 + 2.6 * k, 26 + 2.4 * j
            P.put('PalletBox', x, y, 0, 0, 'Logistics/Pallets')
            if R.random() < 0.6:
                P.put('PalletBox', x, y, 0.75, 0, 'Logistics/Pallets')
    for k in range(8):                                  # 정비용 예비 건과 드레서
        P.put('Controller', 293 + 1.2 * k, 44, 0, -90, 'Logistics/Maintenance')
    for k in range(6):
        P.put('TipDresser', 305 + 1.4 * k, 44, 0, 0, 'Logistics/Maintenance')
    # 서쪽 라인 옆 팔레트
    for y in (22, 146):
        for k in range(24):
            if R.random() < 0.75:
                P.put('PalletBox', 24 + 5.8 * k, y, 0, 0, 'Logistics/Pallets')
    # ---- AGV 44대
    spots = []
    for x, y0, y1 in AISLE_X:
        for _ in range(5):
            s = R.choice((-1, 1))
            spots.append((x + s * 1.6, R.uniform(y0, y1), 90 * s))
    for y, x0, x1 in AISLE_Y:
        n = 6 if x1 - x0 > 200 else 4
        for _ in range(n):
            s = R.choice((-1, 1))
            spots.append((R.uniform(x0, x1), y + s * 0.9 if y not in (12, 156) else y + s * 2.2, 0 if s > 0 else 180))
    spots = spots[:39]
    for k in range(5):                                  # 충전 대기
        spots.append((254 - 2.6 * k, 20.2, 90))
        P.put('Controller', 254 - 2.6 * k, 21.9, 0, -90, 'Logistics/AGV/Charger')
    for i, (x, y, yaw) in enumerate(spots):
        P.put('AGV', x, y, 0, yaw, 'Logistics/AGV')
        if i < 39:
            load = R.random()
            if load < 0.45:
                P.put('PartRack', x, y, 0.36, yaw, 'Logistics/AGV')
            elif load < 0.75:
                P.put('PalletBox', x, y, 0.36, yaw, 'Logistics/AGV')
    P.agv = len(spots)
    return P


STAGES = {'03_floor_side': floor_side, '04_body_build': body_build, '05_moving_complete': moving_complete}

if __name__ == '__main__':
    import sys
    for name, fn in STAGES.items():
        if len(sys.argv) > 2 and sys.argv[2] not in name:
            continue
        P = fn()
        print(name, P.save(sys.argv[1] + '/' + name), P.robots, sum(P.robots.values()), 'AGV', P.count.get('AGV', 0))
