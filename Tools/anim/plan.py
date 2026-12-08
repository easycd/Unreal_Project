"""로봇 작업 경로 생성. 길이 cm, 시간 s, 각도 도. 한 주기는 T_CYCLE 초이고 모든 로봇이 같은 주기로 돈다."""
import math
import os
import sys

import numpy as np

import kin

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'meshgen'))
import robot as rb  # noqa: E402

T_CYCLE = 48.0
WHY = {}                 # 작업을 못 잡은 이유 집계 (점검용)


DEBUG = False


def why(k):
    WHY[k] = WHY.get(k, 0) + 1
COLS = 512
VMAX = np.array([100.0, 95.0, 105.0, 190.0, 190.0, 280.0])      # 관절 최고 속도 (도/s)
HOME = np.array(rb.HOME, float)


def unit(v):
    v = np.asarray(v, float)
    return v / max(np.linalg.norm(v), 1e-9)


def move_time(qa, qb, k=1.0):
    return max(1.5 * float((np.abs(np.asarray(qb) - np.asarray(qa)) / (VMAX * k)).max()), 0.3)


class Traj:
    """관절 키 목록. 구간마다 부드럽게(S) 또는 등속(L)으로 잇는다."""

    def __init__(self, q0, t0):
        self.keys = [(float(t0), np.array(q0, float), 'S')]

    @property
    def t(self):
        return self.keys[-1][0]

    @property
    def q(self):
        return self.keys[-1][1]

    def move(self, q, dur=None, k=1.0, lin=False):
        q = np.asarray(q, float)
        if dur is None:
            dur = move_time(self.q, q, k)
        self.keys.append((self.t + dur, q, 'L' if lin else 'S'))

    def dwell(self, d):
        if d > 0:
            self.keys.append((self.t + d, self.q.copy(), 'L'))

    def shift(self, dt):
        self.keys = [(t + dt, q, m) for t, q, m in self.keys]

    def at(self, t):
        ts = [k[0] for k in self.keys]
        t0 = ts[0]
        t = t0 + (t - t0) % T_CYCLE
        i = int(np.searchsorted(ts, t, 'right'))
        if i >= len(ts):
            return self.keys[-1][1]
        ta, qa, _ = self.keys[i - 1]
        tb, qb, m = self.keys[i]
        u = (t - ta) / max(tb - ta, 1e-9)
        if m == 'S':
            u = u * u * (3 - 2 * u)
        return qa + (qb - qa) * u

    def sample(self):
        assert self.t <= self.keys[0][0] + T_CYCLE + 1e-6, 'cycle overrun %.1f' % (self.t - self.keys[0][0])
        return np.array([self.at(c * T_CYCLE / COLS) for c in range(COLS)])


class Bot:
    def __init__(self, tool, x, y, z, yaw):
        self.tool = tool
        self.tcp = np.array(rb.TCP[tool], float)
        self.pos = np.array([x, y, z], float)
        self.yaw = yaw
        self.B = kin.base_frame(x, y, z, yaw)
        self.Bi = np.linalg.inv(self.B)
        self.traj = None
        self.work = 0            # 처리한 작업 수 (타점, 경로 점, 검사점, 이재)
        self.weld = []           # 가압 구간 (s)

    def ik(self, Tw, prev):
        return kin.ik(self.Bi @ Tw, self.tcp, prev)

    def tcp_w(self, q):
        return self.B @ kin.fk(q, self.tcp)[2]

    def samples(self, q, tip=24.0):
        """충돌 검사용 점(월드)과 반지름. 툴 끝 tip cm 는 뺀다."""
        w, fl, tc, j3 = kin.fk(q, self.tcp)
        pts = [j3 + (w - j3) * u for u in (0.3, 0.55, 0.8, 1.0)]
        rad = [13.0, 12.0, 11.0, 11.0]
        f0, p1 = fl[:3, 3], tc[:3, 3]
        ln = float(np.linalg.norm(p1 - f0))
        n = max(1, int((ln - tip) / 11))
        for i in range(n + 1):
            pts.append(f0 + (p1 - f0) * (i / n) * max(ln - tip, 0) / ln)
            rad.append(9.0)
        P = (self.B[:3, :3] @ np.array(pts).T).T + self.B[:3, 3]
        return P, np.array(rad)

    def capsule(self, q):
        """로봇끼리 간섭 검사용 점: 하완, 전완, 툴."""
        w, fl, tc, j3 = kin.fk(q, self.tcp)
        j2 = kin.rz(math.radians(q[0])) @ [kin.J2X, 0, kin.J2Z]
        pts = [j2 + (j3 - j2) * u for u in (0.0, 0.5, 1.0)] + [j3 + (w - j3) * u for u in (0.33, 0.66, 1.0)]
        f0, p1 = fl[:3, 3], tc[:3, 3]
        pts += [f0 + (p1 - f0) * u for u in (0.25, 0.6, 1.0)]
        rad = [20.0, 16.0, 16.0, 13.0, 12.0, 12.0, 12.0, 11.0, 8.0]
        return (self.B[:3, :3] @ np.array(pts).T).T + self.B[:3, 3], np.array(rad)

    def hits(self, q, obst):
        P, r = self.samples(q)
        if (P[:, 2] < 12.0).any():
            return True
        if obst is None:
            return False
        d, _ = obst.query(P)
        return bool((d < r).any())

    def path_hits(self, qa, qb, obst, n=4):
        return any(self.hits(qa + (qb - qa) * u, obst) for u in np.linspace(0, 1, n + 2)[1:-1])

    def ready(self, q):
        """작업 자세 q 쪽을 바라보는 대기 자세."""
        r = HOME.copy()
        r[0] = q[0]
        return r


def _cap_at(o, t):
    """다른 로봇의 시각 t 캡슐 (0.25 s 단위로 기억해 둔다)."""
    k = int(round((t % T_CYCLE) * 16))
    c = o.__dict__.setdefault('_cap', {})
    if k not in c:
        c[k] = o.capsule(o.traj.at(k / 16.0))
    return c[k]


def clash(bot, q, t, others, margin=11.0):
    """시각 t 에 자세 q 가 이미 경로가 정해진 다른 로봇과 겹치는가."""
    if not others:
        return False
    P, r = bot.capsule(q)
    for o in others:
        if o is bot or o.traj is None or np.linalg.norm(o.pos[:2] - bot.pos[:2]) > 560:
            continue
        Po, ro = _cap_at(o, t)
        d = np.linalg.norm(P[:, None, :] - Po[None, :, :], axis=2) - r[:, None] - ro[None, :]
        if d.min() < margin:
            if DEBUG:
                why('c:%s%s@%d' % (type(o).__name__[0], getattr(o, 'tool', '?'), int(t)))
            return True
    return False


def seg_clash(bot, tr, ta, tb, others):
    """경로 tr 의 ta~tb 구간이 다른 로봇과 겹치는가."""
    if not others:
        return False
    return any(clash(bot, tr.at(k / 16.0), k / 16.0, others) for k in range(int(math.floor(ta * 16)), int(math.ceil(tb * 16)) + 1))


def _rot_about(v, axis, deg):
    a = math.radians(deg)
    return v * math.cos(a) + np.cross(axis, v) * math.sin(a) + axis * (axis @ v) * (1 - math.cos(a))


def solve_spot(bot, f, prev, obst, back=14.0):
    """타점 하나의 접근 자세와 가압 자세. 건 X 가 플랜지 안쪽, Z 가 판 법선."""
    p, n = np.asarray(f['p'], float), unit(f['n'])
    d = f.get('d')
    if d is None:
        v = p - bot.pos
        v[2] = 0
        v = v - n * (n @ v)
        if np.linalg.norm(v) < 1e-3:
            return None
        d, angs = unit(v), (0, 30, -30, 60, -60, 90, -90)
    else:
        d, angs = unit(d - n * (n @ d)), (0, 25, -25, 50, -50, 75, -75)
    for a in angs:
        da = _rot_about(d, n, a)
        for zs in (1, -1):
            R = np.c_[da, np.cross(zs * n, da), zs * n]
            qs = bot.ik(kin.frame(R, p), prev)
            if qs is None:
                why('ik')
                continue
            qa = bot.ik(kin.frame(R, p - da * back), qs)
            if qa is None or np.abs(qa - qs).max() > 50:
                why('ik-back')
                continue
            if bot.hits(qs, obst) or bot.hits(qa, obst):
                why('hit')
                continue
            return qa, qs
    return None


def _start(bot, t0, rng, lag=1.2):
    return Traj(HOME, t0 + (rng.uniform(0, lag) if rng else 0))


def _finish(bot, tr, t1, others=()):
    tr.move(HOME)
    bot.traj = tr
    return tr


def _safe(bot, tr, n0, ts, others):
    """방금 붙인 구간(n0 부터)과 그 뒤 곧바로 복귀하는 길이 이웃과 겹치지 않는가. 겹치면 구간을 되돌린다."""
    if not others:
        return True
    n1 = len(tr.keys)
    tr.move(HOME)
    bad = seg_clash(bot, tr, ts, tr.t, others)
    del tr.keys[n1:]
    if bad:
        del tr.keys[n0:]
    return not bad


def _reach_ok(bot, tr, q, qa, obst):
    """현재 자세에서 qa 로 가는 길. 바로 못 가면 대기 자세를 거친다. 못 가면 None."""
    if not bot.path_hits(q, qa, obst):
        return []
    via = [bot.ready(q), bot.ready(qa)]
    seq = [q] + via + [qa]
    if any(bot.path_hits(seq[i], seq[i + 1], obst) for i in range(3)):
        return None
    return via


def _midpoints(did):
    """이미 찍은 타점 사이의 중간 타점 (같은 플랜지에서 피치를 절반으로)."""
    out = []
    for a, b in zip(did, did[1:]):
        d = float(np.linalg.norm(np.asarray(a['p'], float) - np.asarray(b['p'], float)))
        na, nb = unit(a['n']), unit(b['n'])
        if 7.0 < d < 38.0 and na @ nb > 0.9:
            f = {'p': (np.asarray(a['p'], float) + np.asarray(b['p'], float)) / 2, 'n': unit(na + nb)}
            if a.get('d') is not None:
                f['d'] = a['d']
            out.append(f)
    return out


def _weld_loop(bot, tr, q, cur, left, refill, obst, t1, n_max, dwell, others):
    late, did = [], []
    while bot.work < n_max:
        if not left:
            if not refill or tr.t + 4.0 > t1:
                break
            nxt = refill.pop(0)
            if nxt == 'retry':
                left, late = late, []
            elif nxt == 'mid':
                left = _midpoints(did)
            else:
                left = list(nxt)
            continue
        i = int(np.argmin([np.linalg.norm(f['p'] - cur) for f in left]))
        f = left.pop(i)
        sol = solve_spot(bot, f, q, obst)
        if sol is None:
            continue
        qa, qs = sol
        via = _reach_ok(bot, tr, q, qa, obst)
        if via is None:
            why('via')
            continue
        seq = [q] + via + [qa]
        go = sum(move_time(seq[k], seq[k + 1]) for k in range(len(seq) - 1))
        need = go + 0.6 + dwell + move_time(qa, HOME)
        if tr.t + need > t1:
            why('time')
            break
        n0, ts = len(tr.keys), tr.t
        for v in via:
            tr.move(v)
        tr.move(qa)
        tr.move(qs, 0.3)
        tw = tr.t
        tr.dwell(dwell)
        tr.move(qa, 0.3)
        if not _safe(bot, tr, n0, ts, others):
            why('clash')
            late.append(f)
            continue
        bot.weld.append((tw, tw + dwell))
        q, cur = qa, np.asarray(f['p'], float)
        bot.work += 1
        did.append(f)
        bot.used.append(id(f))
        bot.spots.append(f)


def plan_weld(bot, feats, obst, t0, t1, rng, n_max=14, dwell=0.55, others=()):
    """스폿 용접: 가까운 타점부터 차례로. others 는 먼저 경로가 정해진 이웃 로봇."""
    tr = _start(bot, t0, rng)
    bot.used, bot.spots = [], []
    _weld_loop(bot, tr, HOME.copy(), bot.tcp_w(HOME)[:3, 3], list(feats), ['retry'], obst, t1, n_max, dwell, others)
    return _finish(bot, tr, t1, others)


def weld_more(bot, feats, obst, t1, others, add=8, dwell=0.55):
    """이미 잡힌 용접 궤적 뒤에 타점을 더 붙인다 (구역의 남은 타점, 미뤘던 타점, 중간 타점 순)."""
    tr = bot.traj
    if tr is None or bot.work == 0 or len(tr.keys) < 4 or not getattr(bot, 'spots', None):
        return 0
    w0 = bot.work
    tr.keys.pop()                                              # 복귀 구간을 떼고 마지막 접근 자세에서 잇는다
    q = tr.q.copy()
    n_did = len(bot.spots)
    _weld_loop(bot, tr, q, bot.tcp_w(q)[:3, 3], list(feats), ['retry', 'mid'], obst, t1, w0 + add, dwell, others)
    if bot.work == w0 and n_did >= 2:                          # 새 타점이 없으면 찍은 타점 사이를 채운다
        _weld_loop(bot, tr, q, bot.tcp_w(q)[:3, 3], _midpoints(bot.spots), [], obst, t1, w0 + add, dwell, others)
    tr.move(HOME)
    bot.__dict__.pop('_cap', None)
    return bot.work - w0


def plan_path_more(bot, path, obst, t1, speed, standoff, others=(), gap=0.4):
    """경로 작업을 하나 더 잇는다. 이미 잡힌 궤적 뒤에 붙이고, 안 되면 그대로 둔다."""
    tr0, w0, weld0 = bot.traj, bot.work, list(bot.weld)
    if tr0 is None or tr0.t + gap + 5.0 > t1:
        return False
    plan_path(bot, path, obst, tr0.t + gap, t1, None, speed, standoff, others=others)
    if bot.work > w0 and bot.traj is not None and bot.traj.t <= t1 + 1e-6:
        bot.traj.keys = tr0.keys + bot.traj.keys
        bot.__dict__.pop('_cap', None)
        return True
    bot.traj, bot.work, bot.weld = tr0, w0, weld0
    return False


def plan_path(bot, path, obst, t0, t1, rng, speed=20.0, standoff=0.0, lead=12.0, others=()):
    """경로 따라가기 (실러, 레이저 브레이징, 롤러 헤밍). 툴 X 가 면을 향한다."""
    P = np.array([np.asarray(f['p'], float) + unit(f['n']) * standoff for f in path])
    N = np.array([unit(f['n']) for f in path])
    if len(P) < 4:
        bot.traj = _finish(bot, _start(bot, t0, rng), t1)
        return bot.traj
    tg = np.gradient(P, axis=0)
    best = []
    for mode in range(4):
        run, prev = [], HOME
        for i in range(len(P)):
            t = unit(tg[i] - N[i] * (N[i] @ tg[i]))
            zh = (t, -t, np.cross(N[i], t), -np.cross(N[i], t))[mode]
            R = kin.look(-N[i], zh)
            q = bot.ik(kin.frame(R, P[i]), prev)
            ok = q is not None and not bot.hits(q, obst) and (not run or np.abs(q - prev).max() < 45)
            why('p-ik' if q is None else ('p-ok' if ok else 'p-hit'))
            if ok:
                run.append((i, q, R))
                prev = q
                if len(run) > len(best):
                    best = list(run)
            else:
                run, prev = [], HOME
    tr = _start(bot, t0, rng)
    if len(best) < 4:
        return _finish(bot, tr, t1)
    i0, q0, R0 = best[0]
    qa = bot.ik(kin.frame(R0, P[i0] + N[i0] * lead), q0)
    i1, q1, R1 = best[-1]
    qb = bot.ik(kin.frame(R1, P[i1] + N[i1] * lead), q1)
    qa = q0 if qa is None else qa
    qb = q1 if qb is None else qb
    seg = [float(np.linalg.norm(P[best[k + 1][0]] - P[best[k][0]])) for k in range(len(best) - 1)]
    room = t1 - tr.t - move_time(HOME, qa) - 1.0 - move_time(qb, HOME)
    sp = max(speed, sum(seg) / max(room, 1.0))
    if sp > speed * 2.5:                                   # 시간 안에 못 끝내면 뒤를 자른다
        sp = speed * 2.5
        keep, acc = 1, 0.0
        for s in seg:
            acc += s / sp
            if acc > room:
                break
            keep += 1
        best, seg = best[:keep], seg[:keep - 1]
        i1, q1, R1 = best[-1]
        qb = bot.ik(kin.frame(R1, P[i1] + N[i1] * lead), q1)
        qb = q1 if qb is None else qb
    t_start, tries = tr.t, 0
    while True:
        tr = Traj(HOME, t_start)
        tr.move(qa)
        tr.move(q0, 0.5)
        tw = tr.t
        for (_, q, _), sg in zip(best[1:], seg):
            tr.move(q, max(sg / sp, 0.02), lin=True)
        te = tr.t
        tr.move(qb, 0.5)
        tr.move(HOME)
        if not seg_clash(bot, tr, t_start, tr.t, others):
            break
        why('p-clash')
        tries += 1
        if tries <= 5 and tr.t + 1.5 < t1:                            # 이웃과 겹치면 먼저 출발을 늦춰 본다
            t_start += 1.5
            continue
        best, seg = best[:len(best) - 3], seg[:len(seg) - 3]         # 그래도 겹치면 뒤를 줄인다
        if len(best) < 4:
            return _finish(bot, _start(bot, t0, None), t1)
        i1, q1, R1 = best[-1]
        qb = bot.ik(kin.frame(R1, P[i1] + N[i1] * lead), q1)
        qb = q1 if qb is None else qb
    bot.weld.append((tw, te))
    bot.work += len(best)
    bot.traj = tr
    return tr


def plan_points(bot, pts, obst, t0, t1, rng, standoff=40.0, dwell=1.2, back=0.0, n_max=8, others=()):
    """점마다 멈춰서 하는 작업 (비전 검사, 체결). 툴 X 가 면을 향한다."""
    tr = _start(bot, t0, rng)
    q = HOME.copy()
    cur = bot.tcp_w(HOME)[:3, 3]
    left = list(pts)
    while left and bot.work < n_max:
        i = int(np.argmin([np.linalg.norm(f['p'] - cur) for f in left]))
        f = left.pop(i)
        n = unit(f['n'])
        p = np.asarray(f['p'], float) + n * standoff
        sol = None
        for zh in ((0, 0, 1), (1, 0, 0), (0, 1, 0), (0, 0, -1)):
            R = kin.look(-n, zh)
            qs = bot.ik(kin.frame(R, p), q)
            if qs is None or bot.hits(qs, obst):
                continue
            qa = bot.ik(kin.frame(R, p + n * back), qs) if back else qs
            if qa is None or bot.hits(qa, obst):
                continue
            sol = (qa, qs)
            break
        if sol is None:
            continue
        qa, qs = sol
        via = _reach_ok(bot, tr, q, qa, obst)
        if via is None:
            continue
        seq = [q] + via + [qa]
        go = sum(move_time(seq[k], seq[k + 1]) for k in range(len(seq) - 1))
        need = go + 0.8 + dwell + move_time(qa, HOME)
        if tr.t + need > t1:
            break
        n0, ts = len(tr.keys), tr.t
        for v in via:
            tr.move(v)
        tr.move(qa)
        if back:
            tr.move(qs, 0.4)
        tw = tr.t
        tr.dwell(dwell)
        if back:
            tr.move(qa, 0.4)
        if not _safe(bot, tr, n0, ts, others):
            why('clash')
            continue
        bot.weld.append((tw, tw + dwell))
        q, cur = qa, np.asarray(f['p'], float)
        bot.work += 1
    return _finish(bot, tr, t1, others)


def plan_idle(bot, t0, t1, rng):
    """맡을 작업이 없는 로봇: 제자리에서 툴 점검 동작만 한다 (이웃 쪽으로 돌지 않는다)."""
    tr = _start(bot, t0 + 2.0, rng, 6.0)
    for _ in range(2):
        tr.move(HOME + [0, 14, -8, 0, -25, 0])
        tr.dwell(1.5)
        tr.move(HOME + [0, 14, -8, 0, -25, 180], 1.5)
        tr.dwell(1.5)
        tr.move(HOME + [0, 14, -8, 0, -25, 0], 1.5)
        tr.move(HOME)
        tr.dwell(4.0)
    bot.traj = tr
    return tr


# ---------------------------------------------------------------- 부품 이재

def pick_pose(bot, T_place, phi, r_pick=None, z_pick=None):
    """놓는 자세를 로봇 축 둘레로 phi 도 돌려서 집는 자세를 만든다. r_pick, z_pick 은 로봇 기준 TCP 거리와 높이."""
    L = bot.Bi @ T_place
    Rz = kin.frame(kin.rz(math.radians(phi)), [0, 0, 0])
    Lp = Rz @ L
    p = Lp[:3, 3]
    rho = math.hypot(p[0], p[1])
    if r_pick is not None and rho > 1e-6:
        p[:2] *= r_pick / rho
    if z_pick is not None:
        p[2] = z_pick
    Lp[:3, 3] = p
    return bot.B @ Lp


def _tuck(bot, T, prev):
    """자세는 그대로 두고 TCP 를 몸 쪽으로 당긴 경유 자세."""
    L = bot.Bi @ T
    p = L[:3, 3].copy()
    rho = math.hypot(p[0], p[1])
    for r, dz in ((115, 25), (125, 15), (105, 35), (135, 5), (145, 0), (95, 45), (125, 40), (150, 25)):
        if r > rho + 5:
            continue
        Lt = L.copy()
        Lt[:2, 3] = p[:2] * r / rho
        Lt[2, 3] = min(max(p[2] + dz, 60), 230)
        q = kin.ik(Lt, bot.tcp, prev)
        if q is not None:
            return q
    return None


def plan_transfer(bot, tr, T_pick, T_place, phi, hold=2.0, app=30.0, lift=8.0, grip=0.5):
    """집어서 옮겨 놓기. tr 의 현재 자세에서 시작해 놓고 물러난 자세에서 끝난다.
    반환: (집는 시각, 놓는 시각, 손 떼는 시각) 또는 실패 사유 문자열."""
    xp, xq = T_place[:3, 0], T_pick[:3, 0]
    hint = HOME.copy()
    L = bot.Bi @ T_place
    hint[0] = math.degrees(math.atan2(L[1, 3], L[0, 3]))
    q_pl = bot.ik(T_place, hint)
    if q_pl is None:
        return 'place'
    Tpp = T_place.copy()
    Tpp[:3, 3] -= xp * app
    q_pp = bot.ik(Tpp, q_pl)
    if q_pp is None:
        return 'pre-place'
    swing = abs(phi) > 30
    q_tp = _tuck(bot, Tpp, q_pp) if swing else q_pp
    if q_tp is None:
        return 'tuck'
    h2 = q_tp.copy()
    h2[0] = q_tp[0] + phi
    if h2[0] > 185 or h2[0] < -185:
        h2[0] -= 360 * np.sign(h2[0])
    q_tk = h2                                         # 집는 쪽 경유 자세 (손목은 그대로, 몸통만 돈다)
    q_pk = bot.ik(T_pick, q_tk)
    if q_pk is None:
        return 'pick'
    Tpa = T_pick.copy()
    Tpa[:3, 3] -= xq * 25.0
    q_pa = bot.ik(Tpa, q_pk)
    if q_pa is None:
        return 'pre-pick'
    Tl = T_pick.copy()
    Tl[2, 3] += lift
    q_lf = bot.ik(Tl, q_pk)
    if q_lf is None:
        return 'lift'
    for a, b in ((q_tk, q_pa), (q_pa, q_pk), (q_pk, q_lf), (q_tp, q_pp), (q_pp, q_pl)):
        if np.abs(a - b).max() > 170:
            return 'flip'
    if swing:
        tr.move(q_tk)
    tr.move(q_pa)
    tr.move(q_pk, max(0.7, move_time(q_pa, q_pk)))
    tr.dwell(grip)
    t_pick = tr.t
    tr.move(q_lf, 0.6)
    if swing:
        tr.move(q_tk, k=0.8)
        tr.move(q_tp, k=0.7)
    tr.move(q_pp, k=0.8)
    tr.move(q_pl, max(1.0, move_time(q_pp, q_pl)))
    t_place = tr.t
    tr.dwell(hold)
    t_rel = tr.t
    tr.move(q_pp, 0.8)
    bot.work += 1
    return t_pick, t_place, t_rel


def check_pairs(bots, n=512, margin=2.0):
    """로봇끼리 간섭하는 순간을 찾는다. [(i, j, t, 겹친 깊이)]"""
    out = []
    Q = [[b.capsule(q) for q in b.traj.sample()[::COLS // n]] for b in bots]
    near = [(i, j) for i in range(len(bots)) for j in range(i + 1, len(bots))
            if np.linalg.norm(bots[i].pos[:2] - bots[j].pos[:2]) < 560]
    for i, j in near:
        worst = (0, 0)
        for c in range(n):
            Pi, ri = Q[i][c]
            Pj, rj = Q[j][c]
            d = np.linalg.norm(Pi[:, None, :] - Pj[None, :, :], axis=2) - ri[:, None] - rj[None, :] - margin
            m = float(d.min())
            if m < worst[1]:
                worst = (c * T_CYCLE / n, m)
        if worst[1] < 0:
            out.append((i, j, worst[0], worst[1]))
    return out
