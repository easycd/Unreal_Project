"""배치 목록을 만드는 공용 도구. 좌표는 m 로 쓰고 저장할 때 cm 로 바꾼다."""
import json
import os

CATS = {'Robot': ('Robot', 'Tool'), 'Body': ('Body', 'Door', 'Hood', 'Tailgate', 'Fender'),
        'Building': ('Column', 'Truss', 'Purlin', 'WallPanel', 'RoofPanel', 'DockDoor', 'HighbayLight', 'LinearLight',
                     'CableTray', 'Duct', 'Platform', 'Stairs', 'Box')}


def asset_path(name):
    for cat, pre in CATS.items():
        if name.startswith(pre):
            return '%s/SM_%s' % (cat, name)
    return 'Equipment/SM_%s' % name


class Layout:
    def __init__(self):
        self.items = []
        self.count = {}

    def put(self, asset, x, y, z=0.0, yaw=0.0, folder='', scale=None, cm=False):
        """asset 은 SM_ 를 뺀 이름. x, y, z 는 m (cm=True 면 cm)."""
        k = 1 if cm else 100
        self.count[asset] = self.count.get(asset, 0) + 1
        it = {'a': asset_path(asset), 'n': '%s_%04d' % (asset, self.count[asset]),
              'p': [round(x * k, 1), round(y * k, 1), round(z * k, 1)], 'r': yaw, 'f': folder}
        if scale:
            it['s'] = list(scale)
        self.items.append(it)

    def box(self, mat, x0, y0, x1, y1, z=0.0, h=0.02, folder=''):
        """바닥 사각형 (m). 단위 박스를 스케일해서 놓는다.
        한 변이 170m 를 넘으면 반으로 나눈다. 300m 급 박스는 에디터에서 조명이 검게 깨진다."""
        if abs(x1 - x0) > 170:
            xm = (x0 + x1) / 2
            self.box(mat, x0, y0, xm, y1, z, h, folder)
            self.box(mat, xm, y0, x1, y1, z, h, folder)
            return
        self.put('Box_' + mat, (x0 + x1) / 2, (y0 + y1) / 2, z, 0, folder, (abs(x1 - x0), abs(y1 - y0), h))

    def save(self, prefix, chunk=500):
        """prefix_000.json 식으로 나눠 저장한다 (에디터 쪽 파일 읽기 한도 80KB)."""
        os.makedirs(os.path.dirname(prefix), exist_ok=True)
        n = 0
        for i in range(0, len(self.items), chunk):
            json.dump(self.items[i:i + chunk], open('%s_%03d.json' % (prefix, n), 'w'), separators=(',', ':'))
            n += 1
        return len(self.items), n
