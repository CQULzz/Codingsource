"""Render the saved regression trace. Optional Pillow + Noto Sans CJK SC."""
import json
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont
from .demo import trace
from .terrain import T


def render(result, path):
    p = result["narrow"]
    route = p["plan"]
    scene = Image.new("RGB", (1360, 850), "#FFFFFF")
    d = ImageDraw.Draw(scene)
    ink, soft, teal, red = "#153044", "#50677D", "#007D73", "#B84939"

    def label(x, y, text, size=21, color=ink, bold=False):
        weight = "Bold" if bold else "Regular"
        f = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-"+weight+".ttc", size, index=2)
        d.text((x, y), text, font=f, fill=color, anchor="lm")

    def xy(i, j):
        return round(272+i*8.5), round(562-j*8.5)

    def dot(pt, size, color, fill):
        x, y = xy(*pt[:2])
        d.ellipse((x-size, y-size, x+size, y+size), fill=fill, outline=color, width=3)

    label(64, 53, "XYθ 路网如何绕过新增障碍", 36, bold=True)
    label(65, 102, "离线合成单测    /    相同起终点与搜索上限    /    每格 4 cm", 21, soft)
    d.rectangle([xy(-24, 50), xy(120, -18)], fill="#F3F7FA")
    for i in range(-24, 121, 12):
        d.line([xy(i, 50), xy(i, -18)], "#E3EBF1", 1)
    for j in range(-12, 50, 12):
        d.line([xy(-24, j), xy(120, j)], "#E3EBF1", 1)
    for pt in p["unvisited"]:
        dot(pt, 5, "#99AEBE", "#FFFFFF")
    for x, y, u, v in p["wall_boxes"]:
        d.rectangle([xy(x-.5, v+.5), xy(u+.5, y-.5)], fill=ink)
    for i in range(0, 96, 3):
        d.line([xy(i, 0), xy(i+1.8, 0)], red, 5)
    x, y = p["portals"][1]
    d.rectangle([xy(x-T.A/T.S, y+T.B/T.S), xy(x+T.A/T.S, y-T.B/T.S)],
                fill="#CBEBE5", outline=teal, width=3)
    points = [xy(*u[:2]) for u in trace(route["start"], route["word"])]
    d.line(points, teal, 7, joint="curve")
    for pt in route["waypoints"]:
        dot(pt, 9, teal, "#FFFFFF")
    label(240, 596, "起点", 21, bold=True)
    label(1064, 596, "目标", 21, bold=True)
    label(622, 194, "开口 %.2f m" % p["opening_m"], 23, bold=True)
    label(622, 226, "车宽 %.2f m" % (2*T.B), 20, soft)
    label(608, 600, "原路线被撤销", 21, red, True)
    label(795, 309, "重新规划的车心轨迹", 21, teal, True)
    label(113, 204, "○  已扫未驶枢纽", 20, soft)
    label(66, 758, "固定分块触及搜索上限。保留窄口中心与进出口后，找到通过逐段扫体检查的路线。", 22, ink, True)
    label(66, 802, "浅绿色为通过窄口时的车体轮廓。该例用于排查失败原因，未验证真实传感误差与车辆跟踪误差。", 20, soft)
    scene.save(path)


if __name__ == "__main__":
    folder = Path(__file__).parent
    render(json.loads((folder/"demo.json").read_text()), folder/"route.png")
