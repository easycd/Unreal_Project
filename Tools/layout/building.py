"""2단계: 건물 골조, 외벽, 지붕, 바닥 구획."""
from core import Layout

LX, LY, BAY, H = 336, 168, 24, 14          # 건물 크기 (m)
NX, NY = LX // BAY, LY // BAY

# 통로 (x0, y0, x1, y1)
AISLES = [(4, 6, 332, 18), (4, 150, 332, 162),            # 남, 북 주통로
          (4, 6, 16, 162), (168, 6, 176, 162), (322, 6, 332, 162),   # 서, 중앙, 동 횡통로
          (16, 48.5, 168, 52), (16, 116, 168, 119.5),     # 사이드-플로어 사이
          (176, 119.5, 322, 123), (176, 48.5, 322, 52)]


def build():
    L = Layout()
    # 바닥 슬래브와 통로
    L.box('FloorGray', 0, 0, LX, LY, -0.3, 0.3, 'Floor')
    for x0, y0, x1, y1 in AISLES:
        L.box('FloorGreen', x0, y0, x1, y1, 0, 0.004, 'Floor/Aisle')
        w = 0.12
        for a, b, c, d in ((x0, y0, x1, y0 + w), (x0, y1 - w, x1, y1), (x0, y0, x0 + w, y1), (x1 - w, y0, x1, y1)):
            L.box('LineYellow', a, b, c, d, 0, 0.007, 'Floor/Line')
    # 기둥
    for i in range(NX + 1):
        for j in range(NY + 1):
            L.put('Column_1400', i * BAY, j * BAY, 0, 0, 'Building/Column')
    # 트러스: Y 방향(주), X 방향(연결)
    for i in range(NX + 1):
        for j in range(NY):
            L.put('Truss_2400', i * BAY, j * BAY, H - 2.2, 90, 'Building/Truss')
    for j in range(NY + 1):
        for i in range(NX):
            L.put('Truss_2400', i * BAY, j * BAY, H - 2.2, 0, 'Building/Truss')
    # 지붕
    for i in range(NX):
        for j in range(NY):
            L.put('RoofPanel_2400', i * BAY, j * BAY, H, 0, 'Building/Roof')
    # 외벽 (골이 바깥을 향하게)
    for i in range(NX):
        L.put('WallPanel_2400', i * BAY, -0.3, 0, 0, 'Building/Wall')
        L.put('WallPanel_2400', (i + 1) * BAY, LY + 0.3, 0, 180, 'Building/Wall')
    for j in range(NY):
        L.put('WallPanel_2400', -0.3, (j + 1) * BAY, 0, -90, 'Building/Wall')
        L.put('WallPanel_2400', LX + 0.3, j * BAY, 0, 90, 'Building/Wall')
    # 출입 셔터: 서쪽 물류 입구, 북쪽 도장공장 출구
    for y in (12, 84, 156):
        L.put('DockDoor', 0.1, y, 0, 90, 'Building/Door')
    L.put('DockDoor', 180, LY - 0.1, 0, 0, 'Building/Door')
    L.put('DockDoor', 327, LY - 0.1, 0, 0, 'Building/Door')
    # 고천장 조명
    for i in range(LX // 12):
        for j in range(LY // 12):
            L.put('HighbayLight', 6 + i * 12, 6 + j * 12, H - 3.0, 0, 'Building/Light')
    # 천장 덕트와 케이블 트레이 (라인 위쪽)
    for y in (60, 108):
        for i in range(LX // 6 - 2):
            L.put('Duct_600', 9 + i * 6, y, H - 3.6, 0, 'Building/Duct')
    for y in (78, 90, 30, 42, 126, 138):
        for i in range(LX // 6 - 4):
            L.put('CableTray_600', 15 + i * 6, y, 7.2, 0, 'Building/CableTray')
    return L


if __name__ == '__main__':
    import sys
    print(build().save(sys.argv[1]))
