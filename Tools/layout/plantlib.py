"""라인·셀을 놓으면서 로봇 작업과 설비 동작까지 함께 만드는 도구. 배치 좌표는 m, 동작 계산은 cm."""
import math
import os
import random
import sys

import numpy as np
import trimesh
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path += [os.path.join(HERE, '..', 'meshgen'), os.path.join(HERE, '..', 'anim')]
import car  # noqa: E402
import factory  # noqa: E402
import feat  # noqa: E402
import kin  # noqa: E402
import plan  # noqa: E402
import robot as rb  # noqa: E402
from build import SYMMETRIC, grip_frame  # noqa: E402
from core import Layout  # noqa: E402
from plan import COLS, HOME, Bot, Traj  # noqa: E402

T = plan.T_CYCLE
PITCH = 6.0
D_ROBOT, D_PLAT, D_FENCE = 2.55, 5.2, 7.8
Z_SKID, Z_BODY = 0.50, 0.92
T_MOVE = 6.0                    # 차체 이송 시간 (s)
RISERS = (60, 120, 180, 240)
ZH = 480.0                      # 드롭 리프터 하우징 밑면 높이 (cm)
LIFT_T = 2.6                    # 리프터 승강 시간 (s)


def TM(x, y, z, yaw=0.0):
    return kin.frame(kin.rz(math.radians(yaw)), [x, y, z])


def pyr(R):
    """회전 행렬 -> 언리얼 (pitch, yaw, roll) 도."""
    p = math.degrees(math.asin(max(-1.0, min(1.0, R[2, 0]))))
    y = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    r = math.degrees(math.atan2(-R[2, 1], R[2, 2]))
    return p, y, r


_PART = {}
SIGNS = []          # 표지판 문구 (제목, 부제). 순서가 아틀라스 칸 번호
ANDON = []          # 현황판 문구 (제목, 수치). 아틀라스 끝 칸부터 거꾸로 쓴다
ATLAS = 128         # 아틀라스 칸 수 (4 x 32)


def part_info(name):
    """(차체 좌표 바운드, 표면 점). 부품 이름이나 묶음 이름."""
    if name not in _PART:
        a = car.build(name)
        m = trimesh.util.concatenate([x for x, _ in a.items])
        pts = trimesh.sample.sample_surface(m, max(300, int(m.area / 16)), seed=1)[0]
        _PART[name] = (np.array(a.bounds()), np.asarray(pts))
    return _PART[name]


def cover(state):
    """부품 집합을 가장 적은 메시로 나타낸다."""
    s, out = set(state), []
    for asm in ('Complete', 'BIW', 'Framed', 'Underbody', 'SideLH', 'SideRH'):
        if set(car.ASSY[asm]) <= s:
            out.append(asm)
            s -= set(car.ASSY[asm])
    return out + [p for p in car.PARTS if p in s]


def to_world(M, feats, g=None):
    R, t = M[:3, :3], M[:3, 3]
    out = []
    for f in feats:
        d = f.get('d')
        out.append({'p': R @ np.asarray(f['p'], float) + t, 'n': R @ np.asarray(f['n'], float),
                    'd': None if d is None else R @ np.asarray(d, float), 'g': g})
    return out


def tree(M, names, extra=None):
    """부품들의 표면 점으로 만든 충돌 검사용 트리 (월드)."""
    pts = [part_info(n)[1] @ M[:3, :3].T + M[:3, 3] for n in names]
    if extra is not None:
        pts.append(extra)
    return cKDTree(np.vstack(pts)) if pts else None


PATH_SP = {'seal': (22.0, 1.0), 'hem': (16.0, 0.0), 'laser': (6.5, 0.3)}      # 경로 작업 속도(cm/s)와 띄움 거리


class Anim:
    """모든 로봇의 관절 경로와 이동체 궤적 블록."""

    def __init__(self):
        self.bots = []
        self.blocks = [np.zeros((COLS, 4))]
        self.keys = {}

    def block(self, tr, key=None):
        """Traj([x, y, z, yaw]) 를 블록으로 등록하고 번호를 돌려준다."""
        if key is not None and key in self.keys:
            return self.keys[key]
        self.blocks.append(tr.sample() if isinstance(tr, Traj) else np.asarray(tr, float))
        if key is not None:
            self.keys[key] = len(self.blocks) - 1
        return len(self.blocks) - 1


class _Parked:
    """대기 자세로 서 있는 로봇 (간섭 검사용)."""

    def __init__(self, bot):
        self.pos, self.traj = bot.pos, self
        self._c = bot.capsule(HOME)

    def at(self, t):
        return HOME

    def capsule(self, q):
        return self._c


def ph(t):
    return (t % T) / T


class Plant(Layout):
    def __init__(self, anim, seed=7):
        super().__init__()
        self.A = anim
        self.rng = random.Random(seed)
        self.robots = {}
        self.fail = []
        self.groups = []            # 간섭 검사를 함께 할 로봇 묶음

    # ------------------------------------------------------------ 이동체 블록
    def kblock(self, keys, key=None):
        """[(시각, [x, y, z, yaw])] 로 블록을 만든다. 값은 놓인 자리 기준 변위(cm, 도)."""
        if key is not None and key in self.A.keys:
            return self.A.keys[key]
        tr = Traj(np.array(keys[0][1], float), keys[0][0])
        for t, v in keys[1:]:
            tr.move(np.array(v, float), t - tr.t)
        return self.A.block(tr, key)

    def step_block(self, dx, dy, dz=0.0, dyaw=0.0, t0=0.0, dur=T_MOVE):
        """앞 자리에서 t0 에 출발해 dur 동안 넘어오는 이송 블록. dx.. 는 앞 자리의 상대 위치."""
        key = ('step', round(dx), round(dy), round(dz), round(dyaw), t0, dur)
        return self.kblock([(0.0, [dx, dy, dz, dyaw]), (t0, [dx, dy, dz, dyaw]), (t0 + dur, [0, 0, 0, 0])] if t0 > 0
                           else [(0.0, [dx, dy, dz, dyaw]), (dur, [0, 0, 0, 0])], key)

    def sign(self, text, sub, x, y, z, yaw=0.0, scale=1.0, folder='Signs'):
        key = (text, sub)
        if key not in SIGNS:
            SIGNS.append(key)
        i = SIGNS.index(key)
        self.put('Sign', x, y, z, yaw, folder, scale=(scale, scale, scale), cpd=[i % 4, i // 4])

    def andon(self, title, sub, x, y, z, yaw=0.0, folder='Andon'):
        """현황판과 화면 글자 면."""
        key = (title, sub)
        if key not in ANDON:
            ANDON.append(key)
        i = ATLAS - 1 - ANDON.index(key)
        self.put('AndonBoard', x, y, z, yaw, folder)
        self.put('AndonFace', x, y, z, yaw, folder, cpd=[i % 4, i // 4])

    # ------------------------------------------------------------ 로봇
    def add_bot(self, zone, bot, folder, riser=True):
        bot.row = len(self.A.bots)
        bot.zone, bot.folder = zone, folder
        self.A.bots.append(bot)
        x, y, z = bot.pos
        if riser and z >= 60:
            self.put('Riser_%d' % round(z), x, y, 0, bot.yaw, folder, cm=True)
        tip = kin.fk((0,) * 6, rb.TCP[bot.tool])[2][:3, 3]          # 용접 불빛을 낼 툴 끝 위치
        self.put('RobotA_' + bot.tool, x, y, z, bot.yaw, folder, cm=True, cpd=[bot.row, 0, 0] + [round(float(v), 2) for v in tip], bs=2.5)
        self.robots[zone] = self.robots.get(zone, 0) + 1
        return bot

    def grip(self, bot_xy, prod, part):
        """부품을 잡는 TCP 자세(월드)와 메시 이름. 좌우 대칭 부품은 로봇에 가까운 쪽을 잡는다."""
        best = None
        for mir in ((False, True) if part in SYMMETRIC else (False,)):
            G, tool = grip_frame(part, mir)
            Tw = prod @ G
            d = np.linalg.norm(Tw[:2, 3] - bot_xy)
            if best is None or d < best[0]:
                best = (d, Tw, tool, 'Held_%s%s' % (part, 'M' if mir else ''))
        return best[1:]

    def _try(self, tool, x, y, yaw, zs, steps, phi0, pull, t0=0.0):
        """받침 높이와 집는 위치를 바꿔 가며 이재 경로를 찾는다. steps: [('in'|'out', T_prod)]."""
        why = ''
        for z in zs:
            bot = Bot(tool, x, y, z, yaw)
            L = bot.Bi @ steps[0][1]
            rho, zp = math.hypot(L[0, 3], L[1, 3]), L[2, 3]
            az = math.degrees(math.atan2(L[1, 3], L[0, 3]))
            phi = max(min(az + phi0, 178.0), -178.0) - az            # 몸통 회전 한계 안에서
            rs = [rho - pull, rho - pull + 10, rho - pull - 10] if abs(phi) < 30 else [min(rho, 175), 160, 190, 145, 205, 130]
            for dz in (0, -30, 30, -60, 60, -90):
                for r in rs:
                    T_l = plan.pick_pose(bot, steps[0][1], phi, r, zp + dz)
                    tr = Traj(HOME, t0)
                    ev, ok = [], True
                    for kind, T_p, _ in steps:
                        if kind == 'in':
                            if ev:                                      # 셀: 반출 뒤 리프터가 바꿔 올 때까지 기다린다
                                tmp = Traj(tr.q, tr.t)
                                r0 = plan.plan_transfer(bot, tmp, T_l, T_p, phi)
                                if isinstance(r0, str):
                                    ok, why = False, r0
                                    break
                                tr.dwell(max(0.0, ev[-1][3] + 2 * LIFT_T + 2.4 - r0[0]))
                            res = plan.plan_transfer(bot, tr, T_l, T_p, phi)
                        else:
                            res = plan.plan_transfer(bot, tr, T_p, T_l, -phi, hold=1.0)
                        if isinstance(res, str):
                            ok, why = False, res
                            break
                        ev.append((kind,) + res)
                    if not ok:
                        continue
                    lo = self._src_bounds(T_l, steps[0][1], steps[0][2])
                    if lo[2] < 70 or lo[5] > ZH - 40:
                        why = 'height'
                        continue
                    bot.work = len(steps)
                    return bot, tr, T_l, ev
        return why

    def _src_bounds(self, T_l, T_p, bb):
        """리프터 위치에 놓인 부품의 월드 바운드. bb 는 TCP 좌표계에서 본 부품 꼭짓점."""
        c = (T_l[:3, :3] @ bb.T).T + T_l[:3, 3]
        return np.r_[c.min(0), c.max(0)]

    def handler(self, zone, folder, tool, x, y, yaw, prod, part, mode, phi=180.0, t_place=None, block=0,
                zs=RISERS, pull=50.0, state_vis=None):
        """부품을 싣거나(load) 내리거나(unload) 지그에서 바꿔 끼우는(cell) 로봇 한 대.
        x, y 는 cm. 반환: (bot, 이벤트 dict)."""
        Tw, tl, held = self.grip(np.array([x, y]), prod, part)
        bb = part_info(part)[0]
        cs = np.array([[bb[i][0], bb[j][1], bb[k][2]] for i in (0, 1) for j in (0, 1) for k in (0, 1)])
        cs_w = (prod[:3, :3] @ cs.T).T + prod[:3, 3]
        Ti = np.linalg.inv(Tw)
        bbt = (Ti[:3, :3] @ cs_w.T).T + Ti[:3, 3]
        steps = {'load': [('in', Tw, bbt)], 'unload': [('out', Tw, bbt)], 'cell': [('out', Tw, bbt), ('in', Tw, bbt)]}[mode]
        res = self._try(tool, x, y, yaw, zs, steps, phi, pull, t0=0.6)
        if isinstance(res, str):
            self.fail.append('%s %s %s: %s' % (folder, tool, part, res))
            bot = Bot(tool, x, y, zs[0], yaw)
            plan.plan_idle(bot, T_MOVE, T - 1, self.rng)
            self.add_bot(zone, bot, folder)
            return bot, None
        bot, tr, T_l, ev = res
        if t_place is not None:                      # 놓는 시각을 맞춘다
            ref = ev[-1][2] if mode != 'unload' else ev[0][1]
            dt = t_place - ref
            tr.shift(dt)
            ev = [(k, a + dt, b + dt, c + dt) for k, a, b, c in ev]
        tr.move(HOME)
        bot.traj = tr
        self.add_bot(zone, bot, folder)
        M_src = T_l @ Ti @ prod                       # 리프터에 얹힌 부품의 자세
        E = {'bot': bot}
        for kind, tp, tq, trel in ev:                 # 들고 있는 동안만 보이는 부품
            self.put(held, x, y, bot.pos[2], yaw, folder, cm=True, cpd=[bot.row, ph(tp), ph(tq)], bs=4)
            E[kind] = (tp, tq, trel)
        self.lifter(folder, M_src, part, mode, E, bot)
        return bot, E

    # ------------------------------------------------------------ 드롭 리프터
    def lifter(self, folder, M_src, part, mode, E, bot):
        bb = part_info(part)[0]
        cs = np.array([[bb[i][0], bb[j][1], bb[k][2]] for i in (0, 1) for j in (0, 1) for k in (0, 1)])
        w = (M_src[:3, :3] @ cs.T).T + M_src[:3, 3]
        lo, hi = w.min(0), w.max(0)
        c = (lo + hi) / 2
        v = c[:2] - bot.pos[:2]
        along_x = abs(v[0]) > abs(v[1])              # 리프터 X 축(로봇에서 멀어지는 쪽)이 월드 X 인가
        ex, ey = (hi[0] - lo[0], hi[1] - lo[1]) if along_x else (hi[1] - lo[1], hi[0] - lo[0])
        size = None
        for rx, ly in sorted(factory.LIFT_SIZES, key=lambda s: s[0] * s[1]):
            if rx >= 0.55 * ex and ly >= ey + 6:
                size = (rx, ly)
                break
        if size is None:
            size = (230, 200) if ex > 120 else (50, 500)
        z0 = lo[2]
        H = ZH + 14 - z0
        up, dn = np.array([0, 0, H, 0.0]), np.zeros(4)
        if mode == 'load':
            tp = E['in'][0]
            tr = Traj(up, tp - 6.0)
            tr.move(dn, LIFT_T)
            tr.dwell(tp + 1.2 - tr.t)
            tr.move(up, LIFT_T)
            vis = (ph(tp - 6.2), ph(tp))
        elif mode == 'unload':
            _, tq, trel = E['out']
            tr = Traj(up, tq - 5.0)
            tr.move(dn, LIFT_T)
            tr.dwell(trel + 0.8 - tr.t)
            tr.move(up, LIFT_T)
            vis = (ph(tq), ph(trel + 0.8 + LIFT_T))
        else:
            _, tq, trel = E['out']
            tp = E['in'][0]
            tr = Traj(up, tq - 5.0)
            tr.move(dn, LIFT_T)
            tr.dwell(trel + 0.8 - tr.t)
            tr.move(up, LIFT_T)
            tr.dwell(0.6)
            tr.move(dn, LIFT_T)
            tr.dwell(max(tp + 1.2 - tr.t, 0.1))
            tr.move(up, LIFT_T)
            vis = (ph(tq), ph(tp))
        blk = self.A.block(tr)
        yaw = 0 if along_x else 90
        f = folder + '/Lifter'
        bs = 2.0 + H / max(60.0, (hi[2] - lo[2]) / 2)
        self.put('LiftFrame_%dx%d' % size, c[0], c[1], z0, yaw, f, cm=True, cpd=[blk, 0, 0, 1, 0], bs=3)
        self.put('G80_' + part, *M_src[:3, 3], 0, f, cm=True, rot=pyr(M_src[:3, :3]), cpd=[blk, vis[0], vis[1], 1, 0], bs=bs)
        # 하우징: 부품이 올라가 숨는 상부 박스와 천장 고정 로드
        hx, hy = (max(ex, size[0]) + 30, size[1] + 60) if along_x else (size[1] + 60, max(ex, size[0]) + 30)
        x0, x1, y0, y1 = (c[0] - hx / 2) / 100, (c[0] + hx / 2) / 100, (c[1] - hy / 2) / 100, (c[1] + hy / 2) / 100
        zt = ZH / 100
        hh = (hi[2] - lo[2]) / 100 + 0.7
        t = 0.05
        for a, b, cc, d in ((x0, y0, x1, y0 + t), (x0, y1 - t, x1, y1), (x0, y0, x0 + t, y1), (x1 - t, y0, x1, y1)):
            self.box('EquipGray', a, b, cc, d, zt, hh, f)
        self.box('SafetyYellow', x0 - 0.03, y0 - 0.03, x1 + 0.03, y1 + 0.03, zt - 0.08, 0.08, f)
        for sx in (x0 + 0.2, x1 - 0.2):
            self.box('EquipGray', sx - 0.04, (y0 + y1) / 2 - 0.04, sx + 0.04, (y0 + y1) / 2 + 0.04, zt + hh, 11.8 - zt - hh, f)

    # ------------------------------------------------------------ 펜스
    def fence_run(self, x0, x1, y, folder, gates=()):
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
        y = y0
        while y < y1 - 0.01:
            if not (gap and gap[0] - 0.01 <= y < gap[1] - 0.01):
                self.put('Fence_200', x, y, 0, 90, folder)
            y += 2
        self.put('FencePost', x, y1, 0, 0, folder)

    # ------------------------------------------------------------ 작업 배정
    def assign(self, bots, jobs, obst, t0, t1, axis_x=True, centre=None, idx=0, others=(), wide=False):
        """공정 로봇들에게 작업을 나눠 준다. jobs: {'weld': [점], 'seal': [경로], 'hem': [경로], 'laser': [경로],
        'vision': [점], 'bolt': [점]}. bots: [(bot, side)]. 간섭 검사 묶음으로도 등록한다."""
        rng = self.rng
        kind = {'SpotX': 'weld', 'SpotC': 'weld', 'Seal': 'seal', 'Hem': 'hem', 'Laser': 'laser', 'Vision': 'vision',
                'Bolt': 'bolt'}
        ax = 0 if axis_x else 1
        chunks = {}
        for k in ('seal', 'hem', 'laser'):
            chunks[k] = []
            n = max(1, sum(1 for b, _ in bots if kind.get(b.tool) == k))
            for path in jobs.get(k, []):
                ln = sum(np.linalg.norm(path[i + 1]['p'] - path[i]['p']) for i in range(len(path) - 1))
                m = max(1, min(max(int(math.ceil(ln / (120.0 if wide else 230.0))), int(math.ceil(n / max(1, len(jobs[k]))))),
                               max(1, len(path) // 5)))
                step = int(math.ceil(len(path) / m))
                chunks[k] += [path[i:i + step + 1] for i in range(0, len(path) - 1, step)]
        pools = {k: list(jobs.get(k, [])) for k in ('vision', 'bolt')}
        done = list(others)
        spent = set()
        zcand, mine = {}, {}
        wait = {id(b): _Parked(b) for b, _ in bots}       # 아직 경로가 없는 로봇은 대기 자세로 서 있는 것으로 본다
        same = {}
        for b, side in bots:
            same.setdefault(side, []).append(b.pos[ax])
        for b, side in bots:
            k = kind.get(b.tool)
            plan.WHY.clear()
            w0, w1 = t0, t1
            if isinstance(t0, dict):
                w0, w1 = t0.get(k, t0['*'])
            oth = done + [v for k_, v in wait.items() if k_ != id(b)]
            if k == 'weld':
                near = [abs(v - b.pos[ax]) for v in same[side] if abs(v - b.pos[ax]) > 1]
                zone = 420 if wide else (min(near) / 2 + 35 if near else 260)
                cand = [f for f in jobs.get('weld', []) if abs(f['p'][ax] - b.pos[ax]) <= zone
                        and (centre is None or (f['p'][1 - ax] - centre) * side > -18)]
                zcand[id(b)] = cand
                K = max(1, len(cand) // 26)
                plan.plan_weld(b, cand[idx % K::K], obst, w0, w1, rng, others=oth)
                if b.work == 0 and K > 1:
                    plan.plan_weld(b, cand, obst, w0, w1, rng, others=oth)
                if b.work == 0 and not wide:                     # 맡은 구역에 할 수 있는 타점이 없으면 옆 구역까지 본다
                    cand = [f for f in jobs.get('weld', []) if abs(f['p'][ax] - b.pos[ax]) <= 250
                            and (centre is None or (f['p'][1 - ax] - centre) * side > -18)]
                    plan.plan_weld(b, cand, obst, w0, w1, rng, others=oth)
                for fr in (0.25, 0.5, 0.75):                     # 이웃과 시간이 겹쳐 못 했으면 늦게 시작해 본다
                    if b.work == 0:
                        plan.plan_weld(b, cand, obst, w0 + fr * (w1 - w0), w1, rng, others=oth)
                spent.update(getattr(b, 'used', []))
            elif k in ('seal', 'hem', 'laser'):
                sp, so = PATH_SP[k]
                for i in self._near_chunks(b, chunks[k], wide, centre, ax, side):   # 가까운 구간부터 되는 것을 맡는다
                    plan.plan_path(b, chunks[k][i], obst, w0, w1, rng, sp, so, others=oth)
                    if b.traj is not None and b.work > 0:
                        mine[id(b)] = [chunks[k].pop(i)]
                        break
            elif k in ('vision', 'bolt'):
                pts = sorted(pools[k], key=lambda f: np.linalg.norm(f['p'][:2] - b.pos[:2]))
                pts = [f for f in pts if centre is None or (f['p'][1 - ax] - centre) * side > -25][:10 if k == 'vision' else 4]
                if k == 'vision':
                    plan.plan_points(b, pts, obst, w0, w1, rng, 38.0, 1.6, 0.0, 7, others=oth)
                else:
                    plan.plan_points(b, pts, obst, w0, w1, rng, 0.0, 2.4, 12.0, 4, others=oth)
                used = {id(f) for f in pts[:b.work]}
                pools[k] = [f for f in pools[k] if id(f) not in used]
            if b.traj is None or b.work == 0:
                b.weld = []
                plan.plan_idle(b, w0, w1, rng)
                self.fail.append('%s %s #%d (%.0f, %.0f): no work %s win %.1f~%.1f' % (b.folder, b.tool, b.row, b.pos[0], b.pos[1], dict(plan.WHY), w0, w1))
            done.append(b)
            del wait[id(b)]
        # 2차: 모두 한 가지씩 맡은 뒤 남는 시간에 일을 더 준다 (이웃 전체 궤적과 겹치지 않는 것만)
        for sweep in range(3):
            for b, side in bots:
                k = kind.get(b.tool)
                if b.traj is None or b.work == 0 or not b.weld:
                    continue
                w1 = t1
                if isinstance(t0, dict):
                    w1 = t0.get(k, t0['*'])[1]
                oth = [o for o in done if o is not b]
                if k == 'weld':
                    cand = [f for f in zcand.get(id(b), []) if id(f) not in spent]
                    plan.WHY.clear()
                    wb = b.work
                    plan.weld_more(b, cand, obst, w1, oth)
                    if sweep == 2 and b.traj.t + 10.0 < w1:      # 그래도 한가하면 옆 구역의 남은 타점까지 본다
                        cand = [f for f in jobs.get('weld', []) if abs(f['p'][ax] - b.pos[ax]) <= 300 and id(f) not in spent
                                and (centre is None or (f['p'][1 - ax] - centre) * side > -18)]
                        plan.weld_more(b, cand, obst, w1, oth, add=12)
                    if os.environ.get('DBG'):
                        print('more', sweep, b.folder, b.tool, b.row, 'cand', len(cand), 'work', wb, '->', b.work, 'end %.1f/%.1f' % (b.traj.t, w1), dict(plan.WHY), flush=True)
                    spent.update(getattr(b, 'used', []))
                elif k in ('seal', 'hem', 'laser') and sweep < 2 and id(b) in mine:
                    sp, so = PATH_SP[k]
                    got = False
                    for i in self._near_chunks(b, chunks[k], wide, centre, ax, side):
                        if plan.plan_path_more(b, chunks[k][i], obst, w1, sp, so, others=oth):
                            mine[id(b)].append(chunks[k].pop(i))
                            got = True
                            break
                    if not got and k == 'hem' and sweep == 0:    # 헤밍은 예비 굽힘 뒤 같은 구간을 한 번 더 누른다
                        for c in mine[id(b)][::-1]:
                            plan.plan_path_more(b, c[::-1], obst, w1, sp, so, others=oth)

    @staticmethod
    def _near_chunks(b, chunks, wide, centre, ax, side):
        order = []
        for i, c in enumerate(chunks):
            m = np.mean([f['p'] for f in c], axis=0)
            if not wide and centre is not None and (m[1 - ax] - centre) * side < -25:
                continue
            order.append((np.linalg.norm(m[:2] - b.pos[:2]), i))
        return [i for _, i in sorted(order)[:4]]

