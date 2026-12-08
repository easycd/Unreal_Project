"""3~5단계: 라인·셀·반송 설비 배치와 공정 정의. 로봇마다 맡은 작업의 경로까지 여기서 만든다."""
import math

import numpy as np

import plantlib  # noqa: F401  (경로 설정)
import car
import feat
import kin
from build import grip_frame
from plantlib import (D_FENCE, D_PLAT, D_ROBOT, PITCH, RISERS, T, T_MOVE, TM, Z_BODY, Z_SKID, Bot, Plant, cover, part_info,
                      ph, pyr, to_world, tree)


COLS = plantlib.plan.COLS


def R(dx, side, tool, **kw):
    d = dict(dx=dx, side=side, tool=tool)
    d.update(kw)
    return d


def W6():
    return [R(-1.9, -1, 'SpotX'), R(0, -1, 'SpotC'), R(1.9, -1, 'SpotX'), R(-1.9, 1, 'SpotC'), R(0, 1, 'SpotX'), R(1.9, 1, 'SpotC')]


def W4():
    return [R(-1.3, -1, 'SpotX'), R(1.3, -1, 'SpotC'), R(-1.3, 1, 'SpotC'), R(1.3, 1, 'SpotX')]


def four(tool, **kw):
    return [R(-1.3, -1, tool, **kw), R(1.3, -1, tool, **kw), R(-1.3, 1, tool, **kw), R(1.3, 1, tool, **kw)]


def weld_feats(state, groups):
    f = []
    if 'UB' in groups:
        f += feat.welds_for([p for p in state if p in car.UNDERBODY])
    if 'SIDE' in groups:
        f += feat.welds_for([p for p in state if p in car.SIDES])
    if 'UP' in groups and set(state) & set(car.UPPER):
        f += feat.upper_welds()
    return f


# 현황판 표시: 48초 주기(시간당 75대) 기준 교대 누계
ANDON_TEXT = {'Floor': ('플로어 라인', '계획 450   실적 446   가동률 99.1%'),
              'SideRH': ('사이드 RH 라인', '계획 450   실적 444   가동률 98.7%'),
              'SideLH': ('사이드 LH 라인', '계획 450   실적 445   가동률 98.9%'),
              'BodyBuild': ('바디 빌드 라인', '계획 450   실적 441   가동률 98.0%'),
              'Complete': ('바디 컴플리트 라인', '계획 450   실적 440   가동률 97.8%')}


def line(P, zone, name, xs, y, sts, yaw=0.0, off=(0.0, 0.0), state=(), x_in=None, andon=True):
    """이송 라인. sts 는 스테이션 dict 목록:
    robots(로봇 목록), weld(타점 그룹), seal/hem/laser(경로 함수), vision/bolt(점 함수), opts(d, plat, obst, timers), label."""
    state = list(state)
    dirn = 1 if xs[-1] > xs[0] else -1
    prev_bots = []                                # 앞 스테이션 로봇 (경계 너머 간섭을 본다)
    for i, (x, st) in enumerate(zip(xs, sts)):
        f = '%s/ST%02d' % (name, i + 1)
        xp = xs[i - 1] if i else (x_in if x_in is not None else x - dirn * PITCH)
        blk = P.step_block((xp - x) * 100, 0)
        prod = TM(x * 100 + off[0], y * 100 + off[1], Z_BODY * 100, yaw)
        bx, by = x + off[0] / 100, y + off[1] / 100
        opts = st.get('opts', {})
        d_robot = opts.get('d', D_ROBOT)
        P.put('SkidConveyor_600', x, y, 0, 0, f)
        P.put('Skid', x, y, Z_SKID, yaw, f, cpd=[blk, 0, 0, 1, 0], bs=5)
        base = cover(state)
        handlers = [r for r in st['robots'] if 'load' in r or 'unload' in r]
        procs = [r for r in st['robots'] if r not in handlers]
        t_next, last, t_end, gone = T_MOVE + 3.0, T_MOVE + 0.5, T - 0.7, {}
        bots = []
        for r in handlers:
            side = r['side']
            part = r.get('load') or r.get('unload')
            dx = r['dx']
            if dx is None:
                dx = max(-2.2, min(2.2, (prod @ grip_frame(part)[0])[0, 3] / 100 - x))
            phi = r.get('phi', 180.0 * side * r.get('swing', 1))
            mode = 'load' if 'load' in r else 'unload'
            bot, E = P.handler(zone, f, r['tool'], (x + dx) * 100, (y + side * r.get('d', d_robot)) * 100, 90 if side < 0 else -90,
                               prod, part, mode, phi, t_next if mode == 'load' else r.get('t', 41.0), blk,
                               zs=r.get('zs', RISERS), pull=r.get('pull', 50.0))
            bots.append((bot, side, r))
            if mode == 'load':
                tq = E['in'][1] if E else t_next
                P.put('G80_' + part, bx, by, Z_BODY, yaw, f, cpd=[blk, ph(tq), 1.0, 1, 0], bs=5)
                state += car.ASSY.get(part, [part])
                last = max(last, (E['in'][2] if E else tq) + 0.5)
                t_next = tq + r.get('gap', 4.5)
            elif E:
                gone[part] = E['out'][0]
                t_end = min(t_end, E['out'][0] - 3.0)
        for m in base:
            vis = (-1, ph(gone[m])) if m in gone else (0, 0)
            P.put('G80_' + m, bx, by, Z_BODY, yaw, f, cpd=[blk, vis[0], vis[1], 1, 0], bs=5)
        obst = tree(prod, cover(state), opts.get('obst'))
        for g in gone:
            state = [p for p in state if p not in car.ASSY.get(g, [g])]
        for r in procs:
            side = r['side']
            if r.get('up'):                       # 메인벅 게이트 위에 선 로봇
                bot = Bot(r['tool'], (x + r['dx']) * 100, (y + side * 1.95) * 100, 330, 90 if side < 0 else -90)
                P.box('EquipGray', x + r['dx'] - 0.6, y + side * 1.95 - 0.6, x + r['dx'] + 0.6, y + side * 1.95 + 0.6, 3.24, 0.06, f)
                P.add_bot(zone, bot, f, riser=False)
            else:
                bot = Bot(r['tool'], (x + r['dx']) * 100, (y + side * r.get('d', d_robot)) * 100, r.get('z', 60), 90 if side < 0 else -90)
                P.add_bot(zone, bot, f)
            bots.append((bot, side, r))
        jobs = {}
        if 'weld' in st:
            jobs['weld'] = to_world(prod, weld_feats(state, st['weld']))
        for k in ('seal', 'hem', 'laser'):
            if k in st:
                jobs[k] = [to_world(prod, p) for p in st[k]]
        for k in ('vision', 'bolt'):
            if k in st:
                jobs[k] = to_world(prod, st[k])
        P.assign([(b, s) for b, s, _ in bots if b.traj is None], jobs, obst, last, t_end, True, y * 100, idx=i,
                 others=[b for b, _, _ in bots if b.traj is not None] + prev_bots)
        prev_bots = [b for b, _, _ in bots]
        P.groups.append([b for b, _, _ in bots])
        # 주변 설비
        for side in (-1, 1):
            mine = [(b, r) for b, s, r in bots if s == side and not r.get('up')]
            plat = opts.get('plat', True) and mine and not any('load' in r or 'unload' in r for _, r in mine)
            if plat:
                P.put('Platform_600', x, y + side * D_PLAT, 0, 0, f)
            for k, (b, r) in enumerate(mine):
                ryaw = 90 if side < 0 else -90
                rx = b.pos[0] / 100
                cz = 4.5 if plat else 0
                cy = y + side * (D_PLAT + 0.6 if plat else D_FENCE - 1.0)
                P.put('Controller', rx, cy, cz, ryaw, f)
                if b.tool.startswith('Spot'):
                    if opts.get('timers', True):
                        P.put('WeldTimer', rx + 0.9, cy + side * 0.2, cz, -ryaw, f)
                    if k % 2 == 0:
                        P.put('TipDresser', rx + 0.95, y + side * (r.get('d', d_robot) + 0.8), 0, ryaw, f)
            for b, s, r in bots:
                if s == side and r.get('up'):
                    P.put('Controller', x + r['dx'] / 2, y + side * (D_PLAT + 0.6), 4.5, 90 if side < 0 else -90, f)
        if i % 2 == 0:
            P.put('HmiStand', x - 2.2, y - D_FENCE - 0.6, 0, 90, f)
        if 'label' in st:
            P.sign('ST%02d %s' % (i + 1, st['label'][0]), st['label'][1], x, y - D_FENCE, 3.1, 0, 0.42, name + '/Sign')
        if i % 4 == 1:
            P.put('Stairs_450', x - 2.6, y - D_FENCE + 0.55, 0, 0, '%s/Stairs' % name)
            if andon:
                ax = x + (3 if x % 24 == 0 else 0)
                P.andon(*ANDON_TEXT[zone], ax, y - D_FENCE, 5.6, 0, '%s/Andon' % name)
    a, b = min(xs) - PITCH / 2, max(xs) + PITCH / 2
    gates = [x + 1 for i, x in enumerate(xs) if i % 3 == 0]
    P.fence_run(a, b, y - D_FENCE, name + '/Fence', gates)
    P.fence_run(a, b, y + D_FENCE, name + '/Fence', [g for g in gates[1::2]])
    for x in (a, b):
        P.fence_cross(x, y - D_FENCE, y + D_FENCE - 0.2, name + '/Fence', gap=(y - 1.8, y + 1.8))
    return state


def jig_pose(part, x, y, z, flat=0):
    """지그 위 부품 자세. flat=+1/-1 이면 옆으로 눕혀서 바깥면이 위를 보게 한다."""
    bb = part_info(part)[0]
    Rm = kin.rx(math.radians(90 * flat)) if flat else np.eye(3)
    cs = np.array([[bb[i][0], bb[j][1], bb[k][2]] for i in (0, 1) for j in (0, 1) for k in (0, 1)]) @ Rm.T
    lo, hi = cs.min(0), cs.max(0)
    return kin.frame(Rm, [x * 100 - (lo[0] + hi[0]) / 2, y * 100 - (lo[1] + hi[1]) / 2, z * 100 - lo[2]])


def cell(P, zone, x, y, folder, part, kind, half=5.0, half_y=5.0, fence=True, swing=1):
    """독립 셀: 지그 + 둘러선 로봇 + 드롭 리프터. kind 에 따라 로봇 배치와 공정이 다르다."""
    flat = 0
    jobs = {}
    if kind == 'floor':             # 플로어 모듈: 용접 5 + 이재 1
        jig, z, gs, phi, pull = 'JigSmall', 0.95, 1, 180.0, 50
        bb = part_info(part)[0]
        ex = (bb[1][0] - bb[0][0]) / 200 + 1.45
        robots = [(-1.9, -2.5, 90, 'SpotX'), (0, -2.5, 90, 'SpotC'), (1.9, -2.5, 90, 'SpotX'),
                  (-ex, 0, 0, 'SpotC'), (ex, 0, 180, 'SpotX')]
        grip = (0, 2.5, -90)
        jobs['weld'] = feat.welds_for([part])
    elif kind == 'side':            # 사이드 인너/아우터: 긴 판넬이라 리프터가 로봇 앞에 선다
        gs = -1 if (part.startswith('SideInner')) == part.endswith('LH') else 1
        jig, z, phi, pull = 'JigStation', 0.95, 0.0, 60
        robots = [(-1.9, gs * 2.0, -90 * gs, 'SpotX'), (1.9, gs * 2.0, -90 * gs, 'SpotC'),
                  (-1.9, -gs * 2.0, 90 * gs, 'SpotC'), (0, -gs * 2.0, 90 * gs, 'SpotX'), (1.9, -gs * 2.0, 90 * gs, 'SpotC')]
        grip = (0, gs * 2.5, -90 * gs)
        jobs['weld'] = feat.welds_for([part])
    elif kind == 'roof':            # 루프: 용접 2 + 실러 1 + 이재 1
        jig, z, gs, phi, pull = 'JigSmall', 1.0, 1, 180.0, 50
        robots = [(-1.6, -2.3, 90, 'SpotC'), (0, -2.3, 90, 'Seal'), (1.6, -2.3, 90, 'SpotC')]
        grip = (0, 2.3, -90)
        jobs['weld'] = feat.edge_welds('Roof')
        jobs['seal'] = [feat.perimeter('Roof', 6.0, 6.0)]
    else:                           # 무빙 파트: 헤밍 2 + 실러 1 + 용접 1 + 이재 1
        jig, z, gs, phi, pull = 'JigSmall', 1.0, 1, 180.0 * swing, 50
        flat = (1 if part[-1] in 'LH' and not part.endswith('RH') else -1) if part.startswith(('Door', 'Fender')) else 0
        bb = part_info(part)[0]
        hy = (bb[1][2] - bb[0][2] if flat else bb[1][1] - bb[0][1]) / 200
        ex, ey = min(1.7, max(1.15, (bb[1][0] - bb[0][0]) / 200 + 0.75)), min(2.1, hy + 1.45)
        robots = [(0, -ey - 0.45, 90, 'Seal'), (-ex, -ey, 90, 'Hem'), (ex, -ey, 90, 'Hem'), (-2.3 * swing, 2.1, -90, 'SpotC')]
        if part.startswith('Fender'):                 # 펜더는 단품 판넬이라 헤밍 없이 브래킷 용접과 실러만 한다
            robots = [(-ex, -ey, 90, 'SpotX'), (ex, -ey, 90, 'SpotC'), (-2.0 * swing, 1.9, -90, 'SpotC'), (2.0 * swing, 1.9, -90, 'SpotX')]
        grip = (0, 2.1, -90)
        jobs['weld'] = feat.edge_welds(part)
        if not part.startswith('Fender'):
            jobs['hem'] = [feat.perimeter(part, 6.0, 1.0)]
        if not part.startswith('Fender'):
            jobs['seal'] = [feat.perimeter(part, 6.0, 5.0)]
    prod = jig_pose(part, x, y, z, flat)
    P.put(jig, x, y, 0, 0, folder)
    tool = grip_frame(part)[1]
    gbot, E = P.handler(zone, folder, tool, (x + grip[0]) * 100, (y + grip[1]) * 100, grip[2], prod, part, 'cell', phi,
                        None, 0, pull=pull)
    vis = (ph(E['in'][1]), ph(E['out'][0])) if E else (0, 0)
    P.put('G80_' + part, *(prod[:3, 3] / 100), 0, folder, rot=pyr(prod[:3, :3]), cpd=[0, vis[0], vis[1], 1, 0])
    a = (E['in'][2] + 0.8) if E else 3.0
    end = (T + E['out'][0] - 1.6) if E else T - 1.0
    win = {'*': (a, end)}
    if kind == 'moving':
        win = {'seal': (a, a + 6.0), 'hem': (a + 6.3, end), 'weld': (a + (12.5 if 'hem' in jobs else 0), end), '*': (a, end)}
    if kind == 'roof':
        win = {'seal': (a, a + 9.0), 'weld': (a + 9.3, end), '*': (a, end)}
    bots = []
    for i, (dx, dy, ryaw, tl) in enumerate(robots):
        b = Bot(tl, (x + dx) * 100, (y + dy) * 100, 60, ryaw)
        P.add_bot(zone, b, folder)
        bots.append((b, int(np.sign(dy))))
        P.put('Controller', x - half + 0.9 + i * 1.1, y + half_y + 0.9, 0, -90, folder)
        if tl.startswith('Spot') and i % 2 == 0:
            P.put('TipDresser', x + dx + (0.95 if dy else 0), y + dy + (0.8 * np.sign(dy) if dy else 1.0), 0, ryaw, folder)
    P.put('Controller', x - half + 0.9 + len(robots) * 1.1, y + half_y + 0.9, 0, -90, folder)
    W = {k: ([to_world(prod, p) for p in v] if k in ('seal', 'hem') else to_world(prod, v)) for k, v in jobs.items()}
    P.assign(bots, W, tree(prod, [part]), win, None, True, y * 100, others=[gbot], wide=True)
    P.groups.append([b for b, _ in bots] + [gbot])
    if fence:
        P.fence_run(x - half, x + half, y - half_y, folder, [x - 1])
        P.fence_run(x - half, x + half, y + half_y, folder)
        P.fence_cross(x - half, y - half_y, y + half_y - 0.2, folder)
        P.fence_cross(x + half, y - half_y, y + half_y - 0.2, folder)
        P.put('HmiStand', x - 2.4, y - half_y - 0.6, 0, 90, folder)
        P.put('SignalTower', x - half, y - half_y, 2.2, 0, folder)


def flow(P, pts, meshes, folder, t0=0.0, dur=T_MOVE):
    """반송 구간: pts[k-1] 에서 pts[k] 로 한 주기에 한 칸씩 넘어간다. pts 는 (x, y, z, yaw) m.
    meshes 는 (에셋, z 보정 m, 차체와 함께 도는가[, 고정 yaw, y 보정 m]) 목록."""
    for k in range(1, len(pts)):
        a, b = pts[k - 1], pts[k]
        for asset, dz, turn, *rest in meshes:
            yaw0 = rest[0] if rest else 0.0
            dy = rest[1] if len(rest) > 1 else 0.0
            dyaw = (a[3] - b[3]) if turn else 0.0
            blk = P.step_block((a[0] - b[0]) * 100, (a[1] - b[1]) * 100, (a[2] - b[2]) * 100, dyaw, t0, dur)
            P.put(asset, b[0], b[1] + dy, b[2] + dz, b[3] if turn else yaw0, folder, cpd=[blk, 0, 0, 1, 0], bs=6)


# ---------------------------------------------------------------- 3단계

def floor_side(A):
    """플로어 라인(154대)과 사이드 라인 LH/RH(각 75대)."""
    P = Plant(A)
    for i in range(6):
        cell(P, 'Floor', 28 + i * 12, 60, 'Floor/FrontEnd/Cell%d' % (i + 1), 'FrontModule', 'floor', half_y=6.0)
    for i in range(2):
        cell(P, 'Floor', 28 + i * 12, 108, 'Floor/CenterFloor/Cell%d' % (i + 1), 'CenterFloor', 'floor', half_y=6.0)
    for i in range(5):
        cell(P, 'Floor', 64 + i * 12, 108, 'Floor/RearFloor/Cell%d' % (i + 1), 'RearFloor', 'floor', half_y=6.0)
    P.sign('프런트 엔드 모듈 용접', 'FRONT END MODULE SUB-ASSY', 28, 54, 5.6, 0, 1.0)
    P.sign('센터 플로어 용접', 'CENTER FLOOR SUB-ASSY', 28, 102, 5.6, 0, 1.0)
    P.sign('리어 플로어 용접', 'REAR FLOOR SUB-ASSY', 64, 102, 5.6, 0, 1.0)
    # 플로어 메인: 투입 2, 용접 10, 실러 1, 용접 1, 검사 1
    sts = [
        dict(robots=[R(None, 1, 'Grip', load='FrontModule'), R(None, -1, 'Grip', load='CenterFloor', gap=5.0)], weld=[],
             label=('모듈 투입', 'FRONT MODULE · CENTER FLOOR LOADING')),
        dict(robots=[R(-1.7, -1, 'Grip', load='RearFloor', phi=90.0), R(-0.6, 1, 'GripS', load='SillInnerLH', swing=-1),
                     R(0.7, -1, 'GripS', load='SillInnerRH'), R(1.4, 1, 'GripS', load='SeatCross')], weld=[],
             label=('리어 플로어·실 투입', 'REAR FLOOR · SILL · CROSS MEMBER LOADING')),
    ]
    sts += [dict(robots=W6(), weld=['UB'], label=('언더보디 용접', 'UNDERBODY SPOT WELDING')) for _ in range(10)]
    sts += [dict(robots=four('Seal'), seal=feat.seal_paths('Underbody'), label=('실러 도포', 'SEALER APPLICATION')),
            dict(robots=W4(), weld=['UB'], label=('마무리 용접', 'RESPOT WELDING')),
            dict(robots=[R(0, -1, 'Vision'), R(0, 1, 'Vision')], vision=feat.inspect_points('Underbody'),
                 label=('비전 검사', 'VISION INSPECTION'))]
    xs = [66 + 6 * i for i in range(15)]
    line(P, 'Floor', 'Floor/Main', xs, 84, sts, x_in=60)
    P.sign('플로어 라인', 'FLOOR LINE · 언더보디 조립', 66, 84, 5.7, 90, 1.0)
    for x in range(24, 63, 6):                        # 투입 전 컨베이어와 빈 스키드
        P.put('SkidConveyor_600', x, 84, 0, 0, 'Floor/Main/Infeed')
    flow(P, [(x, 84, Z_SKID, 0) for x in range(24, 61, 6)], [('Skid', 0, False)], 'Floor/Main/Infeed')
    P.put('Skid', 24, 84, Z_SKID, 0, 'Floor/Main/Infeed')
    # 사이드 라인
    for zone, y, s in (('SideRH', 36, -1), ('SideLH', 132, 1)):
        h = 'LH' if s > 0 else 'RH'
        for i in range(4):
            part = ('SideInner' if i < 2 else 'SideOuter') + h
            cell(P, zone, 28 + i * 12, y, '%s/Sub/Cell%d' % (zone, i + 1), part, 'side')
        P.sign('사이드 %s 서브 조립' % h, 'SIDE %s INNER · OUTER SUB-ASSY' % h, 28, y - 5, 5.6, 0, 1.0)
        sts = [dict(robots=[R(None, -s, 'Grip', load='SideInner' + h, phi=0.0, pull=60), R(None, s, 'Grip', load='SideOuter' + h, phi=0.0, pull=60)],
                    weld=[], opts=dict(plat=False), label=('인너·아우터 합체', 'SIDE INNER · OUTER MARRIAGE'))]
        near = dict(d=2.0)
        sts += [dict(robots=W6(), weld=['SIDE'], opts=near, label=('사이드 용접', 'SIDE SPOT WELDING')) for _ in range(7)]
        # 안쪽 면에서 하는 검사와 실러: 바깥 면 점을 안쪽으로 뒤집어 쓴다
        insp = [{'p': f['p'] - f['n'] * 14, 'n': -f['n']} for f in feat.inspect_points('BIW') if f['p'][1] * s > 0]
        seal = [[{'p': f['p'] - f['n'] * 9 + [0, 0, 6], 'n': -f['n']} for f in p]
                for p in feat.seal_paths('BIW') if np.mean([f['p'][1] for f in p]) * s > 0]
        sts += [dict(robots=W4(), weld=['SIDE'], opts=near, label=('마무리 용접', 'RESPOT WELDING')),
                dict(robots=[R(None, s, 'Grip', unload='Side' + h, phi=0.0, pull=60), R(-1.3, -s, 'Vision', d=2.0), R(1.3, -s, 'Seal', d=2.0)],
                     seal=seal, vision=insp, opts=dict(plat=False), label=('검사·반출', 'INSPECTION · UNLOADING'))]
        xs = [81 + 6 * i for i in range(10)]
        line(P, zone, zone + '/Main', xs, y, sts, off=(58.5, -s * 77.0), x_in=75)
        P.sign('사이드 %s 라인' % h, 'SIDE %s LINE · 사이드 컴플리트' % h, 81, y, 5.7, 90, 1.0)
        P.put('SkidConveyor_600', 75, y, 0, 0, zone + '/Main/Infeed')
        P.put('Skid', 75, y, Z_SKID, 0, zone + '/Main/Infeed')
        P.put('SkidConveyor_600', 141, y, 0, 0, zone + '/Main/Out')
        flow(P, [(135, y, Z_SKID, 0), (141, y, Z_SKID, 0)], [('Skid', 0, False)], zone + '/Main/Out')
        # 사이드 컴플리트를 메인벅으로 넘기는 EMS: 반출 리프터 하우징에서 바디빌드 투입 리프터 하우징까지
        ya, yb = y - s * 0.17, 84 + s * 0.5              # 메시 원점 기준 (판넬 중심은 여기서 s*0.77 바깥)
        za = 4.94
        pts = [(135.585 + 6.3019 * k, ya, za, 0) for k in range(9)]
        n = 8
        pts += [(186, ya + (yb - ya) * k / n, za, 0) for k in range(1, n + 1)]
        flow(P, pts[:9], [('G80_Side' + h, 0, False), ('EmsCarrier', 3.46, False, 0.0, s * 0.77)], zone + '/EMS')
        flow(P, pts[8:], [('G80_Side' + h, 0, False), ('EmsCarrier', 3.46, False, 90.0, s * 0.77)], zone + '/EMS')
        for k in range(8):
            P.put('EmsRail_600', 138.2 + 6.3 * k, ya + s * 0.77, 8.4, 0, zone + '/EMS')
        for k in range(n):
            P.put('EmsRail_600', 186, ya + s * 0.77 + (yb - ya) * (k + 0.5) / n, 8.4, 90, zone + '/EMS')
    return P


# ---------------------------------------------------------------- 4단계

def body_build(A):
    """바디빌드 라인(118대)과 루프 서브 셀(8대)."""
    P = Plant(A, seed=11)
    Y = 84
    # 플로어 컴플리트를 통로 위로 넘기는 구간: 리프터로 올려 EMS 로 건넌 뒤 다시 내린다
    ft = 'BodyBuild/FloorTransfer'
    P.put('Lifter', 155.5, Y, 0, 0, ft)
    P.put('Lifter', 180.5, Y, 0, 180, ft)
    P.put('Skid', 156, Y, Z_SKID, 0, ft)
    P.put('Skid', 180, Y, Z_SKID, 0, ft)
    up = (3.05 - Z_BODY) * 100
    b1 = P.kblock([(0, [-600, 0, 0, 0]), (T_MOVE, [0, 0, 0, 0]), (7.5, [0, 0, 0, 0]), (12.5, [0, 0, up, 0])])
    P.put('G80_Underbody', 156, Y, Z_BODY, 0, ft, cpd=[b1, 0, 0, 1, 0], bs=6)
    P.put('Skid', 156, Y, Z_SKID, 0, ft, cpd=[P.step_block(-600, 0), 0, 0, 1, 0], bs=5)
    flow(P, [(156 + 6 * k, Y, 3.05, 0) for k in range(4)], [('G80_Underbody', 0, False), ('EmsCarrier', 3.15, False)], ft)
    b2 = P.kblock([(0, [-600, 0, up, 0]), (T_MOVE, [0, 0, up, 0]), (7.5, [0, 0, up, 0]), (12.5, [0, 0, 0, 0])])
    P.put('G80_Underbody', 180, Y, Z_BODY, 0, ft, cpd=[b2, 0, 0, 1, 0], bs=6)
    P.put('EmsCarrier', 180, Y, 6.2, 0, ft, cpd=[P.step_block(-600, 0), 0, 0, 1, 0], bs=5)
    for x in (156, 180):
        P.put('EmsCarrier', x, Y, 6.2, 0, ft)
    for x in (159, 165, 171, 177):
        P.put('EmsRail_600', x, Y, 6.2, 0, ft)
    # 본선
    xs = [186, 192, 201, 210] + [219 + 6 * i for i in range(6)] + [255, 261, 267] + [273 + 6 * i for i in range(5)] + [303, 309]
    gate = part_points_gate()
    sts = [dict(robots=[R(-1.9, 1, 'SpotX'), R(0, 1, 'Grip', load='SideLH', phi=0.0), R(1.9, 1, 'SpotC'),
                        R(-1.9, -1, 'SpotC'), R(0, -1, 'Grip', load='SideRH', phi=0.0, gap=1.0), R(1.9, -1, 'SpotX')],
                weld=['SIDE'], opts=dict(d=3.15, plat=False), label=('사이드 세팅', 'SIDE PANEL SETTING')),
           dict(robots=W6(), weld=['SIDE'], label=('가용접', 'TACK WELDING'))]
    for k in (2, 3):
        up4 = [R(dx, sd, tl, up=True) for sd in (-1, 1) for dx, tl in ((-1.6, 'SpotC'), (0, 'SpotX'), (1.6, 'SpotC'))]
        g = np.vstack([gate @ kin.rz(math.radians(a)).T + [xs[k] * 100, (Y + sy) * 100, 0] for a, sy in ((0, -1.75), (180, 1.75))])
        low = [R(dx, sd, 'SpotC') for sd in (-1, 1) for dx in (-1.1, 0.8)]
        sts.append(dict(robots=up4 + low, weld=['SIDE'], opts=dict(d=2.9, timers=False, obst=g),
                        label=('메인 벅 %d' % (k - 1), 'MAIN BUCK · FRAMING')))
    sts += [dict(robots=W6(), weld=['SIDE'], label=('리스폿 용접', 'RESPOT WELDING')) for _ in range(6)]
    sts.append(dict(robots=[R(0.9, 1, 'GripS', load='RoofBowsF'), R(-1.5, -1, 'GripS', load='RoofBowsR', swing=-1),
                            R(-1.6, 1, 'GripS', load='PackageTray', swing=-1), R(0.8, -1, 'Grip', load='Roof', swing=1)],
                    weld=[], opts=dict(plat=False), label=('루프 로딩', 'ROOF · PACKAGE TRAY LOADING')))
    seams = [feat.roof_seam(1), feat.roof_seam(-1)]
    sts += [dict(robots=four('Laser', z=120), laser=seams, label=('레이저 브레이징', 'ROOF LASER BRAZING')),
            dict(robots=four('Laser', z=120), laser=seams, label=('레이저 브레이징 2', 'ROOF LASER BRAZING'))]
    sts += [dict(robots=W6(), weld=['SIDE', 'UP'], label=('리스폿 용접', 'RESPOT WELDING')) for _ in range(5)]
    sts += [dict(robots=four('Seal'), seal=feat.seal_paths('BIW'), label=('실러 도포', 'SEALER APPLICATION')),
            dict(robots=four('Vision'), vision=feat.inspect_points('BIW'), label=('비전 검사', 'IN-LINE VISION INSPECTION'))]
    line(P, 'BodyBuild', 'BodyBuild/Main', xs, Y, sts, state=car.UNDERBODY, x_in=180)
    P.sign('바디 빌드 라인', 'BODY BUILD LINE · 메인 벅 · 루프 조립', 186, Y, 7.4, 90, 1.0)
    for i in (2, 3):                                  # 메인벅 게이트
        f = 'BodyBuild/Main/ST%02d' % (i + 1)
        P.put('FramingGate', xs[i], Y - 1.75, 0, 0, f)
        P.put('FramingGate', xs[i], Y + 1.75, 0, 180, f)
    for i in list(range(4, 10)) + list(range(13, 18)):  # 리스폿 흄 후드
        P.put('FumeHood', xs[i], Y, 4.6, 0, 'BodyBuild/Main/Hood')
        P.put('Duct_600', xs[i], Y, 6.4, 0, 'BodyBuild/Main/Hood')
    # 루프 서브 셀
    for i, x in enumerate((249, 261)):
        cell(P, 'BodyBuild', x, 65, 'BodyBuild/Roof/Cell%d' % (i + 1), 'Roof', 'roof')
    P.sign('루프 서브 조립', 'ROOF PANEL SUB-ASSY', 249, 60, 5.6, 0, 1.0)
    for x in (253.5, 256.5):
        P.put('PartRack', x, 73.4, 0, 0, 'BodyBuild/Roof')
    return P


def part_points_gate():
    """메인벅 게이트의 표면 점 (게이트 좌표). 로봇이 게이트 틀을 피해 가게 한다."""
    import trimesh
    import factory
    a = factory.framing_gate()
    m = trimesh.util.concatenate([x for x, _ in a.items])
    return np.asarray(trimesh.sample.sample_surface(m, int(m.area / 40), seed=2)[0])


# ---------------------------------------------------------------- 5단계

AISLE_X = [(10, 12, 150), (172, 14, 154), (327, 12, 150)]
MOVING = ['DoorFL', 'DoorFR', 'DoorRL', 'DoorRR', 'Hood', 'TrunkLid', 'FenderLH', 'FenderRH']


def moving_complete(A):
    """무빙 파트 셀(80대), 바디 컴플리트 라인(36대), 품질실, 부품 창고."""
    P = Plant(A, seed=23)
    Rg = P.rng
    for i, part in enumerate(MOVING):
        x = 194 + 13.5 * i
        f = 'Moving/Cell%d_%s' % (i + 1, part)
        cell(P, 'Moving', x - 3.2, 105.5, f + '/A', part, 'moving', fence=False, swing=-1)
        cell(P, 'Moving', x + 3.2, 105.5, f + '/B', part, 'moving', fence=False, swing=1)
        half, half_y = 6.0, 5.0
        P.fence_run(x - half, x + half, 105.5 - half_y, f, [x - 1])
        P.fence_run(x - half, x + half, 105.5 + half_y, f)
        P.fence_cross(x - half, 105.5 - half_y, 105.5 + half_y - 0.2, f)
        P.fence_cross(x + half, 105.5 - half_y, 105.5 + half_y - 0.2, f)
        P.put('HmiStand', x - 2.4, 105.5 - half_y - 0.6, 0, 90, f)
        P.put('PartRack', x + 2.6, 105.5 - half_y - 1.2, 0, 0, f)
        P.put('PartRack', x - 3.6, 105.5 - half_y - 1.2, 0, 0, f)
        P.put('SignalTower', x - half, 105.5 - half_y, 2.2, 0, f)
        names = {'DoorFL': '프런트 도어 LH', 'DoorFR': '프런트 도어 RH', 'DoorRL': '리어 도어 LH', 'DoorRR': '리어 도어 RH',
                 'Hood': '후드', 'TrunkLid': '트렁크 리드', 'FenderLH': '펜더 LH', 'FenderRH': '펜더 RH'}
        P.sign(names[part] + ' 헤밍', 'ROLLER HEMMING · SEALING', x, 105.5 - half_y, 3.1, 0, 0.42, 'Moving/Sign')
    P.sign('무빙 파트', 'MOVING PARTS · 도어 · 후드 · 트렁크 · 펜더', 194, 100.5, 5.6, 0, 1.0)
    # ---- 바디빌드 → 컴플리트 횡이송
    Y = 132
    ct = 'Complete/Transfer'
    P.put('Lifter', 315.4, 84, 0, 0, 'BodyBuild/Main/Exit')
    P.put('Lifter', 315.4, Y, 0, 180, ct)
    P.put('SkidConveyor_600', 312, Y, 0, 0, ct)
    for x, y in ((315.4, 84), (315.4, Y)):
        P.put('Skid', x, y, Z_SKID, 0, ct)
        P.put('EmsCarrier', x, y, 6.2, 90, ct)
    up = (2.5 - Z_BODY) * 100
    b1 = P.kblock([(0, [-640, 0, 0, 0]), (T_MOVE, [0, 0, 0, 0]), (7.5, [0, 0, 0, 0]), (12.5, [0, 0, up, 0])])
    P.put('G80_BIW', 315.4, 84, Z_BODY, 0, ct, cpd=[b1, 0, 0, 1, 0], bs=6)
    P.put('Skid', 315.4, 84, Z_SKID, 0, ct, cpd=[P.step_block(-640, 0), 0, 0, 1, 0], bs=5)
    ys = [84 + 6 * k for k in range(8)]
    yaws = [0, 90, 90, 90, 90, 90, 90, 180]
    flow(P, [(315.4, yy, 2.5, a) for yy, a in zip(ys, yaws)], [('G80_BIW', 0, True), ('EmsCarrier', 3.7, False, 90.0)], ct)
    b2 = P.kblock([(0, [0, -600, up, 0]), (T_MOVE, [0, 0, up, 0]), (7.5, [0, 0, up, 0]), (12.5, [0, 0, 0, 0])])
    P.put('G80_BIW', 315.4, Y, Z_BODY, 180, ct, cpd=[b2, 0, 0, 1, 0], bs=6)
    P.put('EmsCarrier', 315.4, Y, 6.2, 90, ct, cpd=[P.step_block(0, -600), 0, 0, 1, 0], bs=5)
    for yy in range(87, 130, 6):
        P.put('EmsRail_600', 315.4, yy, 6.2, 90, ct)
    flow(P, [(315.4, Y, Z_BODY, 180), (312, Y, Z_BODY, 180)], [('G80_BIW', 0, False), ('Skid', Z_SKID - Z_BODY, False)], ct)
    # ---- 컴플리트 라인: 서쪽으로 흐른다
    def hin(*parts):
        return [h for p in parts for h in feat.hinges(p)]
    arch = [feat.wheel_arch(1), feat.wheel_arch(-1)]
    allh = hin('DoorFL', 'DoorFR', 'DoorRL', 'DoorRR', 'Hood', 'TrunkLid')
    insp = feat.inspect_points('Complete')
    sts = [dict(robots=W4(), weld=['SIDE', 'UP'], label=('마무리 용접', 'RESPOT WELDING')),
           dict(robots=[R(0.45, -1, 'Hem'), R(2.3, -1, 'Hem'), R(0.45, 1, 'Hem'), R(2.3, 1, 'Hem')], hem=arch,
                label=('휠아치 헤밍', 'WHEEL ARCH ROLLER HEMMING')),
           dict(robots=[R(None, -1, 'GripS', load='FenderLH', d=3.2), R(None, 1, 'GripS', load='FenderRH', d=3.2, gap=1.0)], bolt=[], opts=dict(plat=False),
                label=('펜더 장착', 'FENDER FITTING')),
           dict(robots=[R(None, -1, 'GripS', load='DoorFL', d=3.2, swing=1), R(-2.6, -1, 'Bolt'),
                        R(None, 1, 'GripS', load='DoorFR', d=3.2, swing=1, gap=1.0), R(-2.6, 1, 'Bolt')], bolt=hin('DoorFL', 'DoorFR'),
                opts=dict(plat=False), label=('프런트 도어 장착', 'FRONT DOOR FITTING')),
           dict(robots=[R(None, -1, 'GripS', load='DoorRL', d=3.2, swing=1), R(-1.5, -1, 'Bolt'),
                        R(None, 1, 'GripS', load='DoorRR', d=3.2, swing=1, gap=1.0), R(-1.5, 1, 'Bolt')], bolt=hin('DoorRL', 'DoorRR'),
                opts=dict(plat=False), label=('리어 도어 장착', 'REAR DOOR FITTING')),
           dict(robots=[R(None, -1, 'Grip', load='Hood', swing=-1), R(1.9, -1, 'Bolt', z=120),
                        R(None, 1, 'GripS', load='TrunkLid', swing=1, gap=1.0), R(-1.2, 1, 'Bolt', z=120)], bolt=hin('Hood', 'TrunkLid'),
                opts=dict(plat=False), label=('후드·트렁크 장착', 'HOOD · TRUNK LID FITTING')),
           dict(robots=four('Bolt'), bolt=allh, label=('체결 토크 확인', 'HINGE TORQUE CHECK')),
           dict(robots=four('Vision'), vision=insp, label=('단차·간격 검사', 'GAP · FLUSH INSPECTION')),
           dict(robots=four('Vision'), vision=insp, label=('외관 검사', 'SURFACE INSPECTION')),
           dict(robots=[R(0, -1, 'Vision'), R(0, 1, 'Vision')], vision=insp, label=('최종 검사', 'FINAL INSPECTION'))]
    xs = [306 - 6 * i for i in range(10)]
    state = line(P, 'Complete', 'Complete/Main', xs, Y, sts, yaw=180.0, state=car.ASSY['BIW'], x_in=312)
    P.sign('바디 컴플리트 라인', 'BODY COMPLETE LINE · 무빙 파트 장착 · 검사', 306, Y, 5.7, 90, 1.0)
    for x in (xs[7], xs[8]):                          # 외관 검사 조명 터널
        for dy, z in ((-2.0, 3.0), (-1.2, 3.45), (0, 3.6), (1.2, 3.45), (2.0, 3.0)):
            for dx in (-1.3, 1.3):
                P.put('LinearLight', x + dx, Y + dy, z, 0, 'Complete/Main/LightTunnel')
    # 수정·피니시 구간 (사람 작업, 로봇 없음) 과 도장공장행 반출
    fin = [(xs[-1] - 6 * k, Y, Z_BODY, 180) for k in range(7)]
    flow(P, fin, [('G80_Complete', 0, False), ('Skid', Z_SKID - Z_BODY, False)], 'Complete/Finish')
    for k in range(1, 6):
        x = fin[k][0]
        f = 'Complete/Finish/ST%02d' % k
        P.put('SkidConveyor_600', x, Y, 0, 0, f)
        if k % 2:
            P.put('HmiStand', x - 2.2, Y - D_FENCE - 0.6, 0, 90, f)
        for dy in (-2.2, 2.2):
            P.put('LinearLight', x, Y + dy, 3.2, 0, 'Complete/Finish/Light')
            P.put('LinearLight', x + 2.6, Y + dy, 3.2, 0, 'Complete/Finish/Light')
        P.put('PalletBox', x + 1.5, Y - 3.4, 0, 0, f)
    P.sign('수정·피니시', 'REPAIR · FINISH', fin[1][0], Y, 5.7, 90, 1.0)
    x_out = fin[6][0]
    co = 'Complete/Out'
    P.put('SkidConveyor_600', x_out, Y, 0, 0, co)
    P.put('Lifter', x_out - 5.6, Y, 0, 180, co)
    xl = x_out - 5.6
    b3 = P.kblock([(0, [560, 0, 0, 0]), (T_MOVE, [0, 0, 0, 0]), (7.5, [0, 0, 0, 0]), (12.5, [0, 0, up, 0])])
    P.put('G80_Complete', xl, Y, Z_BODY, 180, co, cpd=[b3, 0, 0, 1, 0], bs=6)
    P.put('Skid', xl, Y, Z_SKID, 180, co, cpd=[P.step_block(560, 0), 0, 0, 1, 0], bs=5)
    P.put('Skid', xl, Y, Z_SKID, 180, co)
    P.put('EmsCarrier', xl, Y, 6.2, 90, co)
    flow(P, [(xl, Y + 6 * k, 2.5, 180 if k == 0 else 90) for k in range(7)], [('G80_Complete', 0, True), ('EmsCarrier', 3.7, False, 90.0)], co)
    for yy in range(135, 166, 6):
        P.put('EmsRail_600', xl, yy, 6.2, 90, co)
    for a, b, c, d, z, hgt in ((xl - 2.3, 163.4, xl - 2.2, 172, 1.8, 5.0), (xl + 2.2, 163.4, xl + 2.3, 172, 1.8, 5.0),
                               (xl - 2.3, 163.4, xl + 2.3, 172, 6.8, 0.1), (xl - 2.3, 163.4, xl + 2.3, 172, 1.7, 0.1),
                               (xl - 2.3, 171.9, xl + 2.3, 172, 1.8, 5.0)):
        P.box('WallPanel', a, b, c, d, z, hgt, co)             # 도장공장행 연결 통로
    # ---- 품질실 (CMM 2기)
    q = 'Quality/Room'
    x0, x1, y0, y1 = 262, 286, 22, 44
    P.box('FloorBlue', x0, y0, x1, y1, 0.02, 0.01, q)
    for (ax, ay, bx, by) in ((x0, y0, x1, y0 + 0.12), (x0, y1 - 0.12, 271, y1), (275, y1 - 0.12, x1, y1),
                             (x0, y0, x0 + 0.12, y1), (x1 - 0.12, y0, x1, y1)):
        P.box('WallPanel', ax, ay, bx, by, 0, 1.0, q)
        P.box('Glass', ax, ay, bx, by, 1.0, 3.0, q)
        P.box('WallPanel', ax, ay, bx, by, 4.0, 0.8, q)
    P.box('WallPanel', 271, y1 - 0.12, 275, y1, 2.6, 2.2, q)
    P.box('WallPanel', x0 - 0.2, y0 - 0.2, x1 + 0.2, y1 + 0.2, 4.8, 0.2, q)
    for cx in (x0, x1):
        for cy in (y0, y1):
            P.box('EquipGray', cx - 0.15, cy - 0.15, cx + 0.15, cy + 0.15, 0, 4.8, q)
    for i, cx in enumerate((268, 280)):
        c = 'Quality/CMM%d' % (i + 1)
        P.box('EquipGray', cx - 3.6, 31.3, cx + 3.6, 34.7, 0, 0.45, c)
        P.put('G80_Complete', cx, 33, 0.62, 0, c)
        for sy in (-1.95, 1.95):
            P.box('LineWhite', cx + 0.9, 33 + sy - 0.2, cx + 1.4, 33 + sy + 0.2, 0, 3.35, c)
        P.box('LineWhite', cx + 0.85, 30.8, cx + 1.45, 35.2, 3.35, 0.5, c)
        P.box('EquipGray', cx + 0.55, 32.3, cx + 0.85, 32.6, 2.3, 1.5, c)
        P.put('HmiStand', cx - 2.5, 29.8, 0, 90, c)
        for yy in (33, 36.5, 29.5):
            P.put('LinearLight', cx, yy, 4.7, 0, c)
    for x in (264.5, 267, 281, 283.5):
        P.put('Controller', x, 42.8, 0, -90, q)
    P.andon('품질 측정실', '측정 12   합격 12   합격률 100%', 273, y1 + 0.3, 3.9, 180, q)
    P.sign('품질 측정실', 'QUALITY ROOM · CMM', 273, y1 + 0.5, 5.6, 0, 1.0)
    # ---- 부품 창고와 팔레트
    for r, y in enumerate((26.5, 29.3, 34.5, 37.3, 42.5, 45.3)):
        for k in range(19):
            if Rg.random() < 0.9:
                P.put('PartRack', 186 + 3.6 * k, y, 0, 0, 'Logistics/Supermarket/Row%d' % (r + 1))
    P.sign('부품 슈퍼마켓', 'PARTS SUPERMARKET · 프레스 판넬', 218, 24, 5.6, 0, 1.0)
    for k in range(10):
        for j in range(3):
            x, y = 292 + 2.6 * k, 26 + 2.4 * j
            P.put('PalletBox', x, y, 0, 0, 'Logistics/Pallets')
            if Rg.random() < 0.6:
                P.put('PalletBox', x, y, 0.75, 0, 'Logistics/Pallets')
    for k in range(8):
        P.put('Controller', 293 + 1.2 * k, 44, 0, -90, 'Logistics/Maintenance')
    for k in range(6):
        P.put('TipDresser', 305 + 1.4 * k, 44, 0, 0, 'Logistics/Maintenance')
    for y in (22, 146):
        for k in range(24):
            if Rg.random() < 0.75:
                P.put('PalletBox', 24 + 5.8 * k, y, 0, 0, 'Logistics/Pallets')
    return P


# ---------------------------------------------------------------- 6단계

V_AGV, V_TURN, A_AGV, R_TURN = 1.3, 0.6, 0.5, 1.6       # m/s, m/s, m/s², m
BAY, T_STOP, SEG = 2.8, 5.0, 4                           # 하차·회수 자리 간격(m), 정차 시간(s), 블록 수

# 순환 경로: (이름, 차선 사각형, 대수, 공급 도크, 라인 도크, 도크 옆 거리). 도크는 (변, 변 위 좌표). 반시계로 돈다.
LOOPS = [
    ('L1', (10.9, 12.9, 171.1, 49.3), 16, [('L', 30)], [('T', 130), ('T', 90), ('T', 50), ('B', 100)], 1.9),
    ('L2', (10.9, 51.1, 171.1, 116.8), 20, [('L', 86)], [('B', 45.1), ('B', 69.1), ('B', 93.1), ('B', 120), ('B', 150)], 1.9),
    ('L3', (10.9, 118.6, 171.1, 155.1), 16, [('L', 138)], [('B', 50), ('B', 90), ('B', 130), ('T', 100)], 1.9),
    ('L4', (172.9, 12.9, 326.1, 49.3), 16, [('T', 232)], [('B', 200), ('B', 240), ('B', 290), ('T', 300)], 1.9),
    ('L5', (172.9, 51.1, 326.1, 116.5), 20, [('L', 100)], [('B', 255), ('T', 288.5), ('T', 261.5), ('T', 234.5), ('T', 207.5)], 1.9),
    ('L6', (172.9, 122.1, 326.1, 155.1), 16, [('L', 142)], [('B', 258), ('B', 270), ('B', 294), ('T', 250)], 1.45),
]
OUTER = ('L7', (7.0, 9.0, 329.6, 159.4), 14, [('L', 84), ('B', 180), ('T', 180)])


def loop_path(x0, y0, x1, y1, r=R_TURN, ds=0.05):
    """반시계 순환 경로. (s, x, y, yaw, 곡선 여부) 와 변별 시작 s 를 돌려준다."""
    pts, yaw, turn, start = [], [], [], {}
    edges = [('B', (x0 + r, y0), (x1 - r, y0), 0), ('R', (x1, y0 + r), (x1, y1 - r), 90),
             ('T', (x1 - r, y1), (x0 + r, y1), 180), ('L', (x0, y1 - r), (x0, y0 + r), 270)]
    centres = [(x1 - r, y0 + r), (x1 - r, y1 - r), (x0 + r, y1 - r), (x0 + r, y0 + r)]
    s = 0.0
    for (name, a, b, ang), c in zip(edges, centres):
        ln = math.hypot(b[0] - a[0], b[1] - a[1])
        start[name] = (s, a, ang)
        n = int(round(ln / ds))
        for i in range(n):
            u = i / n
            pts.append((a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u))
            yaw.append(ang)
            turn.append(False)
        s += ln
        n = int(round(r * math.pi / 2 / ds))
        for i in range(n):
            th = math.radians(ang - 90 + 90 * i / n)
            pts.append((c[0] + r * math.cos(th), c[1] + r * math.sin(th)))
            yaw.append(ang + 90 * i / n)
            turn.append(True)
        s += r * math.pi / 2
    pts = np.array(pts)
    d = np.linalg.norm(np.diff(np.vstack([pts, pts[:1]]), axis=0), axis=1)
    return np.r_[0, np.cumsum(d)], pts, np.array(yaw, float), np.array(turn), start


def loop_profile(rect, stops):
    """정차점(s 좌표 m)을 넣어 한 바퀴의 시간표를 만든다. 반환: 주기 배수, [SEG*COLS, 4] 궤적(사각형 중심 기준 cm·도), 도착 시각들."""
    S, pts, yaw, turn, start = loop_path(*rect)
    n = len(pts)
    v = np.where(turn, V_TURN, V_AGV)
    stop_i = sorted(int(np.searchsorted(S[:-1], s % S[-1])) % n for s in stops)
    v[stop_i] = 0.0
    ds = np.diff(S)
    for _ in range(2):                                   # 가감속 한계 (한 바퀴를 두 번 돌아 이음매를 맞춘다)
        for i in range(1, n + 1):
            v[i % n] = min(v[i % n], math.sqrt(v[i - 1] ** 2 + 2 * A_AGV * ds[i - 1]))
        for i in range(n - 1, -2, -1):
            v[i % n] = min(v[i % n], math.sqrt(v[(i + 1) % n] ** 2 + 2 * A_AGV * ds[i % n]))
    dt = 2 * ds / np.maximum(v + np.roll(v, -1), 0.05)
    run = float(dt.sum())
    mul = int(math.ceil((run + T_STOP * len(stop_i)) / T))
    dwell = min((mul * T - run) / max(1, len(stop_i)), T_STOP + 1.0)
    dt = dt * (mul * T - dwell * len(stop_i)) / run     # 남는 시간은 주행 속도를 조금 낮춰 맞춘다
    tt, ss, arrive, t = [], [], {}, 0.0
    for i in range(n):
        if i in stop_i:
            arrive[i] = t
            tt.append(t)
            ss.append(S[i])
            t += dwell
        tt.append(t)
        ss.append(S[i])
        t += dt[i]
    tt.append(t)
    ss.append(S[-1])
    tq = np.arange(SEG * COLS) * (mul * T) / (SEG * COLS)
    sq = np.interp(tq, tt, ss)
    idx = np.clip(np.searchsorted(S, sq, 'right') - 1, 0, n - 1)
    fr = ((sq - S[idx]) / np.maximum(ds[idx], 1e-9))[:, None]
    nxt = (idx + 1) % n
    xy = pts[idx] * (1 - fr) + pts[nxt] * fr
    yw = yaw[idx] + ((yaw[nxt] - yaw[idx] + 180) % 360 - 180) * fr[:, 0]
    cx, cy = (rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2
    arr = np.c_[(xy[:, 0] - cx) * 100, (xy[:, 1] - cy) * 100, np.zeros(len(tq)), yw]
    times = [arrive[int(np.searchsorted(S[:-1], s % S[-1])) % n] for s in stops]
    return mul, arr, times, dwell, start


def logistics(A):
    """부품 운반 AGV 118대(순환 7개)와 충전 중 5대, 도크의 대차 교환."""
    P = Plant(A, seed=31)
    DIR = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}

    def spot(start, edge, c):
        """변 위 좌표 c 의 s 값과 차선 위 점, 진행 방향."""
        s0, a, ang = start[edge]
        d = DIR[ang]
        s = s0 + (c - a[0]) * d[0] + (c - a[1]) * d[1]
        return s, (c if d[0] else a[0], c if d[1] else a[1]), ang

    def slide(period, t0, vec, out):
        """도크 대차가 AGV 와 자리 사이를 미끄러지는 블록 (주기 period 초)."""
        t = np.arange(COLS) * period / COLS
        u = np.clip((t - t0 - 1.0) / 2.5, 0, 1)
        u = u * u * (3 - 2 * u)
        k = u if out else 1 - u
        return np.c_[vec[0] * k, vec[1] * k, 15.0 * k, np.zeros(COLS)]

    def near_column(x0, y0, x1, y1, m=0.7):
        """사각형이 건물 기둥(24 m 격자, 보호대 포함 ±m)과 겹치는가."""
        for i in range(int(math.floor((x0 - m) / 24.0)), int(math.ceil((x1 + m) / 24.0)) + 1):
            for j in range(int(math.floor((y0 - m) / 24.0)), int(math.ceil((y1 + m) / 24.0)) + 1):
                if x0 - m < 24 * i < x1 + m and y0 - m < 24 * j < y1 + m:
                    return True
        return False

    def clear_dock(start, edge, c, off):
        """도크 두 자리와 대차가 미끄러지는 길이 기둥을 피하도록 변 위 좌표를 조금 옮긴다."""
        for dc in (0, 0.5, -0.5, 1, -1, 1.5, -1.5, 2, -2, 2.5, -2.5, 3, -3, 3.5, -3.5, 4, -4):
            _, p, ang = spot(start, edge, c + dc)
            d = DIR[ang]
            left = (-d[1], d[0])
            hx, hy = (1.35, 0.75) if d[0] else (0.75, 1.35)
            xs = [p[0] + d[0] * BAY * b + left[0] * o for b in (0, 1) for o in (0, off)]
            ys = [p[1] + d[1] * BAY * b + left[1] * o for b in (0, 1) for o in (0, off)]
            if not near_column(min(xs) - hx, min(ys) - hy, max(xs) + hx, max(ys) + hy):
                return c + dc
        raise ValueError('dock %s %s' % (edge, c))

    for name, rect, n, src, dst, off in LOOPS:
        f = 'Logistics/AGV/' + name
        _, _, _, _, start = loop_path(*rect)
        docks = [spot(start, e, clear_dock(start, e, c, off)) for e, c in src + dst]
        for x0, y0, x1, y1 in ((rect[0], rect[1], rect[2], rect[1]), (rect[2], rect[1], rect[2], rect[3]),
                               (rect[0], rect[3], rect[2], rect[3]), (rect[0], rect[1], rect[0], rect[3])):
            assert not near_column(min(x0, x1) - 0.8, min(y0, y1) - 0.8, max(x0, x1) + 0.8, max(y0, y1) + 0.8, 0.5), (name, x0, y0, x1, y1)
        stops = [x for s, _, _ in docks for x in (s, s + BAY)]
        mul, arr, times, dwell, _ = loop_profile(rect, stops)
        per = mul * T
        blk = [A.block(arr[i * COLS:(i + 1) * COLS]) for i in range(SEG)][0]
        cx, cy = (rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2
        for e, (x0, y0, x1, y1) in zip('BRTL', ((rect[0], rect[1], rect[2], rect[1]), (rect[2], rect[1], rect[2], rect[3]),
                                                (rect[0], rect[3], rect[2], rect[3]), (rect[0], rect[1], rect[0], rect[3]))):
            P.box('LineWhite', min(x0, x1) - 0.03, min(y0, y1) - 0.03, max(x0, x1) + 0.03, max(y0, y1) + 0.03, 0.004, 0.004, f + '/Guide')
        tin = {i: times[2 * i] for i in range(len(docks))}
        tout = {i: times[2 * i + 1] for i in range(len(docks))}
        ns, nd = len(src), len(dst)
        for k in range(n):
            o = k / n
            js, jd = k % ns, ns + k % nd
            P.put('AGV', cx, cy, 0, 0, f, cpd=[blk, 0, 0, mul, o, SEG], bs=260)
            full = ((tout[js] + 3.5) / per, (tin[jd] + 1.0) / per)
            empty = ((tout[jd] + 3.5) / per, (tin[js] + 1.0) / per)
            P.put('PartRack', cx, cy, 0.15, 0, f, cpd=[blk, full[0], full[1], mul, o, SEG], bs=260)
            P.put('PartRackEmpty', cx, cy, 0.15, 0, f, cpd=[blk, empty[0], empty[1], mul, o, SEG], bs=260)
        for i, (s, p, ang) in enumerate(docks):
            collect = i < ns
            m = ns if collect else nd
            j = i if collect else i - ns
            pd = per * m / n                                     # 이 도크에 AGV 가 오는 간격
            d = DIR[ang]
            left = (-d[1], d[0])
            g = '%s/Dock%d' % (f, i + 1)
            t_o = tout[i] - tin[i]
            offp = ((-tin[i] + j * per / n) / pd) % 1.0
            use = min(0.9, max(0.55, (t_o + 4.5) / pd))          # 내려놓은 대차를 다 쓰고 빈 대차로 바뀌는 시점
            for b, (asset, vis) in enumerate(((('PartRackEmpty' if collect else 'PartRack'), (1.0 / pd, 1.0 / pd + use)),
                                              (('PartRack' if collect else 'PartRackEmpty'), (1.0 / pd + use, (t_o + 3.5) / pd)))):
                bx, by = p[0] + d[0] * BAY * b + left[0] * off, p[1] + d[1] * BAY * b + left[1] * off
                vec = (-left[0] * off * 100, -left[1] * off * 100)
                sb = A.block(slide(pd, t_o if b else 0.0, vec, bool(b)))
                P.put(asset, bx, by, 0, ang, g, cpd=[sb, vis[0], vis[1], pd / T, offp, 1], bs=5)
                hx, hy = (1.35, 0.75) if d[0] else (0.75, 1.35)
                P.box('FloorBlue', bx - hx, by - hy, bx + hx, by + hy, 0.004, 0.004, g)
            lab = ('부품 입고 버퍼', 'PARTS BUFFER · 공대차 반납') if collect else ('부품 하차장', 'LINE-SIDE DOCK · 대차 교환')
            P.sign(lab[0], lab[1], p[0] + d[0] * BAY / 2 + left[0] * (off + 0.9), p[1] + d[1] * BAY / 2 + left[1] * (off + 0.9),
                   2.6, ang, 0.3, g)
    # 외곽 순환: 팔레트 운반
    name, rect, n, st = OUTER
    f = 'Logistics/AGV/' + name
    _, _, _, _, start = loop_path(*rect)
    mul, arr, times, dwell, _ = loop_profile(rect, [spot(start, e, c)[0] for e, c in st])
    blk = [A.block(arr[i * COLS:(i + 1) * COLS]) for i in range(SEG)][0]
    cx, cy = (rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2
    for k in range(n):
        P.put('AGV', cx, cy, 0, 0, f, cpd=[blk, 0, 0, mul, k / n, SEG], bs=400)
        P.put('PalletBox', cx, cy, 0.34, 0, f, cpd=[blk, 0, 0, mul, k / n, SEG], bs=400)
        if k % 2 == 0:
            P.put('PalletBox', cx, cy, 1.09, 0, f, cpd=[blk, 0, 0, mul, k / n, SEG], bs=400)
    # 충전소
    for k in range(5):
        x = 254 - 2.6 * k
        P.put('AGV', x, 20.2, 0, 180, 'Logistics/Charger')
        P.box('EquipGray', x + 1.05, 19.75, x + 1.45, 20.65, 0, 1.25, 'Logistics/Charger')
        P.box('SafetyYellow', x + 1.0, 19.7, x + 1.5, 20.7, 1.25, 0.04, 'Logistics/Charger')
        P.box('FloorBlue', x - 1.1, 19.5, x + 1.0, 20.9, 0.004, 0.004, 'Logistics/Charger')
    P.sign('AGV 충전소', 'AGV CHARGING STATION', 248.8, 21.6, 3.2, 0, 0.5, 'Logistics/Charger')
    P.agv = {'loops': [(nm, n) for nm, _, n, _, _, _ in LOOPS] + [(OUTER[0], OUTER[2])], 'static': 5}
    return P


STAGES = {'03_floor_side': floor_side, '04_body_build': body_build, '05_moving_complete': moving_complete,
          '06_logistics': logistics}
