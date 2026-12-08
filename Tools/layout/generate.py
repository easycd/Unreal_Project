"""배치 JSON 과 애니메이션 텍스처를 만든다.  사용: python generate.py <출력 폴더> [단계 이름 일부]"""
import json
import os
import sys
import time

import numpy as np
from PIL import Image

import building
import lines
import plantlib
from plantlib import Anim, plan

COLS, T = plan.COLS, plan.T_CYCLE


def anim_texture(bots, path, rows=4096):
    """관절각 텍스처. 행 = 로봇*6+관절, 열 = 시간. 값 = (각도/720+0.5)*65535 를 R(상위) G(하위), B 는 가압/작업 중 표시."""
    img = np.zeros((rows, COLS, 3), np.uint8)
    img[:, :, 0] = 128
    t = np.arange(COLS) * T / COLS
    for b in bots:
        q = b.traj.sample()
        v = np.clip(np.round((q / 720.0 + 0.5) * 65535), 0, 65535).astype(np.int64)
        on = np.zeros(COLS, bool)
        for a, c in b.weld:
            a, c = a % T, c % T
            on |= ((t >= a) & (t <= c)) if a <= c else ((t >= a) | (t <= c))
        for k in range(6):
            r = b.row * 6 + k
            img[r, :, 0] = v[:, k] >> 8
            img[r, :, 1] = v[:, k] & 255
            img[r, :, 2] = on * 255
    Image.fromarray(img).save(path)


def move_texture(blocks, path, rows=2048):
    """이동체 궤적 텍스처. 행 = 블록*4 + (x, y, z, yaw), 값 = round(v*100)+2^23 을 R G B 24비트로."""
    assert len(blocks) * 4 <= rows, len(blocks)
    img = np.zeros((rows, COLS, 3), np.uint8)
    img[:, :, 0] = 128
    for i, blk in enumerate(blocks):
        v = np.round(np.asarray(blk) * 100).astype(np.int64) + (1 << 23)
        for k in range(4):
            r = i * 4 + k
            img[r, :, 0] = (v[:, k] >> 16) & 255
            img[r, :, 1] = (v[:, k] >> 8) & 255
            img[r, :, 2] = v[:, k] & 255
    Image.fromarray(img).save(path)


if __name__ == '__main__':
    out = sys.argv[1]
    flt = sys.argv[2] if len(sys.argv) > 2 else ''
    os.makedirs(out, exist_ok=True)
    A = Anim()
    report = {}
    fails, groups = [], []
    for name, fn in lines.STAGES.items():
        if flt and flt not in name:
            continue
        t0 = time.time()
        P = fn(A)
        n, files = P.save(os.path.join(out, name))
        report[name] = {'items': n, 'files': files, 'robots': P.robots}
        fails += P.fail
        groups += P.groups
        print(name, n, P.robots, sum(P.robots.values()), '%.0fs' % (time.time() - t0), flush=True)
    print('robots', len(A.bots), 'blocks', len(A.blocks))
    print('fail', len(fails))
    for f in fails:
        print('  ', f)
    work = {}
    for b in A.bots:
        work.setdefault(b.tool, []).append(b.work)
    for k, v in work.items():
        print('  %-7s n=%3d  work avg %.1f  min %d  zero %d' % (k, len(v), np.mean(v), min(v), sum(1 for x in v if x == 0)))
    hit = plan.check_pairs(A.bots)                       # 스테이션 경계를 넘는 이웃까지 전부 본다
    for i, j, t, d in hit:
        print('  간섭 %s %s#%d ~ %s %s#%d  t=%.1f  %.0fcm' % (A.bots[i].folder, A.bots[i].tool, A.bots[i].row,
                                                          A.bots[j].folder, A.bots[j].tool, A.bots[j].row, t, d))
    print('pairs hit', len(hit))
    anim_texture(A.bots, os.path.join(out, 'T_Anim.png'))
    move_texture(A.blocks, os.path.join(out, 'T_Move.png'))
    json.dump({'signs': plantlib.SIGNS, 'andon': plantlib.ANDON, 'report': report, 'robots': len(A.bots), 'blocks': len(A.blocks)},
              open(os.path.join(out, 'meta.json'), 'w'), ensure_ascii=False, indent=1)
