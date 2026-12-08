"""표지판 문구를 한 장의 아틀라스 이미지로 만든다.  사용: python signs.py <meta.json> <출력 png>"""
import json
import sys

from PIL import Image, ImageDraw, ImageFont

FONT = '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc'
COLS, ROWS, W, H = 4, 32, 1024, 128


def tile(title, sub):
    im = Image.new('RGB', (W, 256), (0, 44, 95))
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, W, 10], fill=(0, 170, 210))
    d.rectangle([0, 246, W, 256], fill=(0, 170, 210))
    size = 112
    while size > 40:
        f = ImageFont.truetype(FONT, size)
        if d.textlength(title, font=f) <= W - 80:
            break
        size -= 4
    d.text((W / 2, 104), title, font=f, fill=(255, 255, 255), anchor='mm')
    size = 44
    while size > 20:
        g = ImageFont.truetype(FONT, size)
        if d.textlength(sub, font=g) <= W - 80:
            break
        size -= 2
    d.text((W / 2, 200), sub, font=g, fill=(170, 205, 230), anchor='mm')
    return im.resize((W, H), Image.LANCZOS)


def andon_tile(title, nums):
    """현황판 화면 (306 x 116 비율로 그려서 칸 크기로 줄인다)."""
    im = Image.new('RGB', (W, 388), (8, 12, 16))
    d = ImageDraw.Draw(im)
    f = ImageFont.truetype(FONT, 104)
    d.text((W / 2, 96), title, font=f, fill=(255, 255, 255), anchor='mm')
    d.rectangle([40, 176, W - 40, 182], fill=(0, 170, 210))
    size = 92
    while size > 40:
        g = ImageFont.truetype(FONT, size)
        if d.textlength(nums, font=g) <= W - 70:
            break
        size -= 4
    d.text((W / 2, 282), nums, font=g, fill=(70, 230, 120), anchor='mm')
    return im.resize((W, H), Image.LANCZOS)


if __name__ == '__main__':
    signs = json.load(open(sys.argv[1]))['signs']
    assert len(signs) <= COLS * ROWS, len(signs)
    atlas = Image.new('RGB', (COLS * W, ROWS * H), (0, 44, 95))
    for i, (t, s) in enumerate(signs):
        atlas.paste(tile(t, s), ((i % COLS) * W, (i // COLS) * H))
    andon = json.load(open(sys.argv[1])).get('andon', [])
    assert len(signs) + len(andon) <= COLS * ROWS
    for j, (t, s) in enumerate(andon):                     # 현황판은 끝 칸부터 거꾸로
        i = COLS * ROWS - 1 - j
        atlas.paste(andon_tile(t, s), ((i % COLS) * W, (i // COLS) * H))
    atlas.save(sys.argv[2])
    print(len(signs), 'signs', atlas.size)
