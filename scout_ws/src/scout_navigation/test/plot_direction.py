"""Plot the first common goal and one independently verified turn discrepancy."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np


def draw(report, packets, output):
    data = json.loads(report.read_text())
    page = data["first_goal_page"]
    row = next(q for q in data["witnessed_pages"] if q["version"] == page)
    verified = row["original_ht_audit"]
    case = verified["maximum"]["violation_examples"][0]
    assert verified["directional"]["original_direction_test_passed"]
    assert verified["maximum"]["independent_readers_matched"]
    assert case["command"] in ("+", "-")
    source = packets / row["archive"]
    assert sha256(source.read_bytes()).hexdigest() == data["input_hashes"][page-1]
    k, threshold = case["channel"], case["threshold"]
    with np.load(source, allow_pickle=False) as raw:
        assert int(raw["ns"]) == row["stamp_ns"]
        x, y, res = raw["xy"]
        n = raw["v"].shape[0]//2
        i, j = np.rint((np.array([x, y]) - case["front_m"])/res).astype(int)+n
        scores = raw["s"][:, i, j]
        np.testing.assert_allclose(scores, case["all_scores"], rtol=0, atol=1.e-7)
        valid = (raw["me"] & raw["v"] & ~raw["ob"])
        layer = np.where(valid, np.where(raw["s"][k] < threshold, 1, 2), 0)
    plt.rcParams.update({"font.family":"Noto Sans CJK JP", "axes.unicode_minus":False,
                         "font.size":11, "text.color":"#193348", "axes.labelcolor":"#193348",
                         "xtick.color":"#445e71", "ytick.color":"#445e71"})
    navy, teal, red = "#193348", "#00766c", "#bc3a27"
    fig = plt.figure(figsize=(13.4, 6.5), dpi=150, facecolor="white")
    fig.text(.055,.91, f"同一个目标，八方向评分改变了转向位置", size=21, weight="bold")
    fig.text(.055,.847, f"真实点云回放  /  第 {page} 帧首次锁定目标后同步规划  /  "
             "相同车姿、终点、扫体和搜索预算", size=12, color="#4a6476")
    ax = fig.add_axes([.068,.242,.512,.485])
    right = fig.add_axes([.655,.242,.302,.485])
    w = (n+.5)*res
    ax.imshow(layer[::-1,::-1].T, origin="lower", interpolation="nearest",
              cmap=ListedColormap(["#d6dbe1","#f5d5ca","#edf5f2"]), vmin=0,vmax=2,
              extent=(x-w,x+w,y-w,y+w))
    ax.set(xlim=(.03,2.15), ylim=(1.195,2.465), xlabel="x (m)", ylabel="y (m)")
    ax.set_xticks(np.arange(.2,2.2,.4))
    ax.set_yticks(np.arange(1.2,2.5,.2))
    ax.set_title("规划中心轨迹  /  地图坐标系", loc="left", size=13, pad=12, weight="bold")
    for name, label, color, style in [("directional","八方向",teal,"-"),("maximum","最大聚合",red,"--")]:
        v = np.asarray(verified[name]["trajectory"])
        length = row["results"][name]["path_m"]
        ax.plot(v[:,0], v[:,1], lw=3 if name=="directional" else 2, ls=style, c=color,
                label=f"{label}   {length:.3f} m", zorder=3)
    ax.scatter(*v[0,:2],s=55,color=navy,zorder=5)
    ax.scatter(*v[-1,:2],s=140,color=navy,zorder=5,marker="*")
    ax.annotate("起点",v[0,:2],xytext=(-8,9),textcoords="offset points",ha="center")
    ax.annotate("目标",v[-1,:2],xytext=(0,10),textcoords="offset points",ha="center")
    start, front = case["start"][:2], case["front_m"]
    ax.plot(*zip(start,front), c=red, lw=1.5, ls=":",zorder=4)
    ax.scatter(*start,s=90,ec=red,fc="white",lw=2,zorder=5)
    ax.scatter(*front,s=63,ec=red,fc="white",marker="s",lw=2,zorder=5)
    ax.annotate("原地转向",start,xytext=(-40,23),textcoords="offset points",
                color=red,ha="center",arrowprops={"arrowstyle":"-", "color":red})
    ax.annotate("前缘读数",front,xytext=(11,-4),textcoords="offset points", color=red)
    ax.legend(loc="lower right", frameon=True, facecolor="white", edgecolor="none", fontsize=10)
    right.set_title(f"同一前缘格的 HT 原始分数  /  {front[0]:.2f}, {front[1]:.2f} m",
                    loc="left", size=13, pad=12, weight="bold")
    right.barh(np.arange(8),scores,height=.56,color=[red if z==k else "#7d9bae" for z in range(8)])
    right.set_yticks(np.arange(8),[f"{45*z}°" for z in range(8)])
    right.set(xlim=(0,1.25),ylim=(7.55,-.65))
    right.set_xticks([0,.25,.5,.75,1.])
    right.axvline(threshold,color=navy,ls="--",lw=1.4)
    for z,score in enumerate(scores):
        right.text(score+.02,z,f"{score:.4f}",ha="left",va="center",size=10,
                   color=red if z==k else navy, weight="bold" if z==k else "normal")
    for axis in (ax,right):
        axis.spines[["top","right"]].set_visible(False)
        axis.spines[["left","bottom"]].set_color("#adbec8")
        axis.tick_params(length=3)
    fig.text(.068,.119,f"底图为本帧 {45*k}° 前缘分数。浅红低于转向门槛，浅绿达标，灰色缺证。",size=10)
    fig.text(.655,.119,f"{45*k}° 方向的转向分数须 ≥ {threshold:.2f}，本次为 {scores[k]:.4f}。",size=11,color=red)
    fig.text(.068,.047,"此处仅比较规划结果。底图不代表整车通行能力，评分不达标也不等于实际碰撞。",
             size=10, color="#4a6476")
    fig.savefig(output)
    plt.close(fig)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("report", "packets", "output"):
        p.add_argument(name, type=Path)
    a = p.parse_args()
    draw(a.report, a.packets, a.output)
