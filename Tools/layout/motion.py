"""7단계: 시퀀서에 넣을 동작 데이터. 리스폿 로봇 관절, 차체 이송, AGV 왕복, 현황판 문구."""
import json
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'meshgen'))
import lines  # noqa: E402

FPS = 30
CYCLE = 12 * FPS          # 라인 택트 12초 (시연용으로 줄인 값)
AGV_LOOP = 60 * FPS
POSE = {'A': (0, 25, 20, 0, 40, 0), 'B': (22, 38, 35, 20, 30, 10), 'C': (-25, 12, -8, -30, 55, -20),
        'D': (35, 30, 5, 60, -45, 30), 'E': (-15, 48, 50, 0, -10, 0), 'H': (0, -20, 40, 0, 50, 0)}
RETRACT = (0, -12, 32, 0, 45, 0)
SPOTS = [(-10, -4, -3, 0, 5, 0), (-3, 3, 4, -8, 0, 0), (5, 5, 2, 8, -4, 0), (11, -2, -5, 0, 6, 0)]
# 관절 i 의 부모 기준 위치(cm)와 회전 채널, 부호 (작성 좌표계 → 언리얼 회전)
JOINTS = [((0, 0, 0), 'Rotation.Z', 1), ((33, 0, 68), 'Rotation.Y', -1), ((0, 0, 105), 'Rotation.Y', -1),
          ((0, 0, 22), 'Rotation.X', -1), ((120, 0, 0), 'Rotation.Y', -1), ((0, 0, 0), 'Rotation.X', -1)]
TOOL_AT = (15, 0, 0)
DEMO_STATIONS = ('ST05', 'ST06', 'ST07')


def robot_keys(pose, rng):
    """한 사이클 동안의 관절각 키. 이송 중에는 뒤로 물러나 있다가 네 점을 찍고 돌아간다."""
    w = POSE[pose]
    ph = rng.randint(0, 12)
    pts = [(0, RETRACT), (95 + ph, RETRACT)]
    f = 125 + ph
    for d in SPOTS:
        q = tuple(a + b for a, b in zip(w, d))
        pts += [(f, q), (f + 25, q)]
        f += 45
    pts += [(f - 15 + 30, RETRACT), (CYCLE, RETRACT)]
    return [[[fr, round(JOINTS[j][2] * q[j], 2)] for fr, q in pts] for j in range(6)]


def build():
    rng = random.Random(5)
    plan = {'fps': FPS, 'cycle': CYCLE, 'agv_loop': AGV_LOOP, 'joints': [[list(p), ch] for p, ch, _ in JOINTS],
            'tool_at': list(TOOL_AT), 'robots': [], 'movers': [], 'agvs': [], 'boards': []}
    P = lines.body_build()
    xs = sorted({it['p'][0] for it in P.items if it['a'].endswith('SM_Skid')})
    xs_next = xs[1:] + [31540.0]
    for it in P.items:
        name = it['a'].split('SM_')[-1]
        st = it['f'].split('/')[-1]
        if name.startswith('Robot_') and st in DEMO_STATIONS:
            _, tool, pose = name.split('_')
            plan['robots'].append({'id': '%s_%02d' % (st, len(plan['robots']) + 1), 'p': it['p'], 'yaw': it['r'],
                                   'tool': tool, 'keys': robot_keys(pose, rng)})
        if it['f'].startswith('BodyBuild/Main/ST') and (name == 'Skid' or name.startswith('Body_')):
            x = it['p'][0]
            plan['movers'].append({'name': name.split('_')[0] + '_', 'p': it['p'], 'yaw': it['r'],
                                   'keys': [[0, x], [90, xs_next[xs.index(x)]]]})
    # 첫 공정으로 들어오는 차체 (리프터 → ST01)
    plan['new_movers'] = [{'asset': 'Equipment/SM_Skid', 'label': 'Skid_In', 'p': [18050.0, 8400.0, 50.0], 'keys': [[0, 18050.0], [90, xs[0]]]},
                          {'asset': 'Body/SM_Body_Floor', 'label': 'Body_In', 'p': [18050.0, 8400.0, 92.0], 'keys': [[0, 18050.0], [90, xs[0]]]}]
    # AGV: 통로를 따라 갔다가 돌아온다
    Q = lines.moving_complete()
    agv = [it for it in Q.items if it['f'] == 'Logistics/AGV']
    cur = None
    for it in agv:
        name = it['a'].split('SM_')[-1]
        if name == 'AGV':
            x, y, _ = it['p']
            yaw = it['r']
            if abs(y - 2020) < 1:           # 충전 대기 중인 AGV 는 세워 둔다
                cur = None
                continue
            dx, dy = {0: (1, 0), 180: (-1, 0), 90: (0, 1), -90: (0, -1)}[yaw]
            lo, hi = (2200, 31800) if dx else (1400, 15200)
            pos = x if dx else y
            room = (hi - pos) if (dx + dy) > 0 else (pos - lo)
            d = max(300, min(2400, room - 200))
            cur = {'yaw': yaw, 'axis': 'Location.X' if dx else 'Location.Y', 'from': pos, 'to': pos + (dx + dy) * d, 'items': []}
            plan['agvs'].append(cur)
        if cur is not None:
            cur['items'].append({'name': name.split('_')[0] + '_' if name != 'AGV' else 'AGV_', 'p': it['p']})
    # 현황판 문구
    stat = json.load(open(os.path.join(os.path.dirname(__file__), 'line_status.json')))
    for layout in (lines.floor_side(), P, Q):
        for it in layout.items:
            if it['a'].endswith('SM_AndonBoard') and not it['f'].startswith('Quality'):
                key = it['f'].split('/')[0] if not it['f'].startswith('Floor') else 'Floor'
                s = stat[key]
                txt = '%s<br>PLAN %d   ACT %d<br>UPH %.1f   OEE %.1f%%' % (s['name'], s['plan'], s['actual'], s['uph'], s['oee'])
                plan['boards'].append({'p': it['p'], 'text': txt})
    return plan


if __name__ == '__main__':
    plan = build()
    os.makedirs(sys.argv[1], exist_ok=True)
    parts = {'07_robots': {k: plan[k] for k in ('fps', 'cycle', 'joints', 'tool_at', 'robots')},
             '07_movers': {k: plan[k] for k in ('fps', 'cycle', 'movers', 'new_movers')},
             '07_agvs': {k: plan[k] for k in ('fps', 'agv_loop', 'agvs')},
             '07_boards': {'boards': plan['boards']}}
    for name, data in parts.items():
        path = os.path.join(sys.argv[1], name + '.json')
        json.dump(data, open(path, 'w'), separators=(',', ':'))
        print(name, os.path.getsize(path))
    print(len(plan['robots']), 'robots', len(plan['movers']), 'movers', len(plan['agvs']), 'agvs', len(plan['boards']), 'boards')
