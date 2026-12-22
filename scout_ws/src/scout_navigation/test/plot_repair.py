"""Validate a local reconstruction against two ROS logs and plot the 36-37 repair."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
import numpy as np

from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine
from scout_navigation import lattice as T
from scout_navigation.terrain import world
from compare_profiles import verify


def gather(base):
    profiles = {"baseline":"aligned55","repair":"repair55_dds"}
    logs = {p:base/"replay"/(name+".jsonl") for p,name in profiles.items()}
    ros = {p:[x["result"] for x in map(json.loads,f.read_text().splitlines())
              if x["topic"]=="navigation_status"] for p,f in logs.items()}
    saved = dict(scope="offline edge reconstruction compared with ROS summaries; no simulated motion",
                 ros_sha256={p:sha256(f.read_bytes()).hexdigest() for p,f in logs.items()},
                 ht_sha256=[],pages={})
    engines = {p:Engine("auto",search_profile=p) for p in profiles}
    maps = {}
    for i in range(1,38):
        source = base/"perception/registered"/f"frame_{i:04d}.npz"
        saved["ht_sha256"].append(sha256(source.read_bytes()).hexdigest())
        packet, xyz = load_packet(source)
        for profile,e in engines.items():
            before = e.graph.edges.copy() if e.graph else {}
            e.ingest(packet,xyz)
            row = e.plan()
            audit = ros[profile][i-1]
            for key in ("version","stamp_ns","status","word","path_m","target","changes",
                        "swept_measured_cells","directional_gates"):
                assert json.loads(json.dumps(row[key])) == audit[key], (profile,i,key)
            np.testing.assert_allclose(row["measured_pose"],audit["measured_pose"],rtol=0,atol=1.e-9)
            if i < 35:
                continue
            m = e.mission
            feedback = []
            for change in e.graph.feedback:
                edge = before[change["start"],change["target"]]
                u = edge["start"]
                trace = [world(u)]
                for c in edge["word"]:
                    u = T.next_state(u,c)
                    trace.append(world(u))
                assert u == edge["end"]
                feedback.append(dict(**change,trace=trace,word=edge["word"]))
            data = dict(version=i,stamp_ns=m.ns,measured=e.measured,goal=e.target,status=row["status"],
                    route=e.path, path_check=verify(e,row), edges=feedback,
                    rt=tuple(m.layer.check((8,j,4,1),"-") for j in (42,43)),
                    right_scores=[float(m.scores[8,j][2]) for j in (54,55)],
                    junction_score=float(m.scores[33,57][1]),
                    repair_expansions=row["repair_expansions"])
            saved["pages"].setdefault(i,{})[profile] = data
            if profile == "repair":
                # Values are mission evidence on the current page, not simulated geometry.
                surface = np.array([[2 if (x,y) in m.veto else 1 if (x,y) in m.direct else 0
                                     for x in range(-10,56)] for y in range(23,64)])
                maps[i] = surface
        if i >= 35:
            a,b = saved["pages"][i].values()
            assert a["measured"] == b["measured"] and a["goal"] == b["goal"]
    return saved,maps


def draw(saved,maps,out):
    navy, teal, red, muted = "#162f44","#007566","#b83928","#52697a"
    plt.rcParams.update({"font.family":"Noto Sans CJK JP","axes.unicode_minus":False,
                         "font.size":11,"text.color":navy,"axes.labelcolor":navy,
                         "xtick.color":muted,"ytick.color":muted})
    fig = plt.figure(figsize=(15.0,8.2),facecolor="white",dpi=150)
    pages=saved["pages"]
    base,fix,new = pages[36]["baseline"],pages[36]["repair"],pages[37]["repair"]
    assert base["status"]=="hybrid_budget" and not base["route"]
    assert fix["rt"][0][0]=="direction" and fix["rt"][1][0]=="ok"
    assert [sum(c["status"]=="withdrawn" for c in v["edges"]) for v in (base,fix,new)]==[1,1,2]
    assert all(c["check"]["key"][:3]==(33,57,1) for c in new["edges"])
    assert fix["junction_score"] >= .65 > new["junction_score"]
    fig.text(.044,.923,"相邻 4 厘米，右转判定不同",size=22,weight="bold")
    fig.text(.044,.865,"真实回放第 36 帧固定车姿和目标，只改变搜索分辨率。第 37 帧用新观测重新核验上一帧的两条边。",
             size=12,color=muted)
    fig.text(.955,.932,"离线复核图     /     非 RViz 截图",ha="right",size=11,color=muted)
    for j,(sample,title,comment) in enumerate([
            (base,"36 帧   ·   原版","撤销上一帧的首条边，局部连接预算耗尽"),
            (fix,"36 帧   ·   条件细化",f"细化展开 {fix['repair_expansions']} 次，重获 {fix['path_check']['path_m']:.3f} m 路径"),
            (new,"37 帧   ·   新观测",f"撤销两条旧边，改走 {new['path_check']['path_m']:.3f} m 路径")]):
        left = .044+.316*j
        fig.text(left,.783,title,size=14,weight="bold")
        fig.text(left,.74,comment,size=10.5,color=muted)
        ax=fig.add_axes([left,.438,.286,.271])
        ax.imshow(maps[sample["version"]],origin="lower",interpolation="nearest",
                  extent=(-.42,2.22,.90,2.54),cmap=ListedColormap(["#dfe5e8","#f0f6f4","#e7c2b8"]),
                  vmin=0,vmax=2)
        ax.set(xlim=(-.28,2.12),ylim=(1.05,2.29))
        ax.set_xticks([0,.5,1,1.5,2]); ax.set_yticks([1.2,1.6,2.0])
        ax.tick_params(length=3,labelsize=9)
        ax.spines[["top","right"]].set_visible(False)
        ax.spines[["left","bottom"]].set_color("#b8c4cd")
        for edge in sample["edges"]:
            if j==1 and edge["status"]!="withdrawn":
                continue
            trace=np.array(edge["trace"])
            withdrawn = edge["status"]=="withdrawn"
            ax.plot(trace[:,0],trace[:,1], color=red if withdrawn else "#7892a3",
                    lw=5 if j==2 else 2.1, ls=(0,(3,3)), alpha=.7 if j else 1.,zorder=3)
        if sample["route"]:
            path=np.asarray(sample["route"])
            ax.plot(path[:,0],path[:,1],color=teal,lw=2.6,zorder=4)
        ax.scatter(*sample["measured"][:2],s=47,c=navy,zorder=8)
        ax.scatter(*sample["goal"][:2],s=140,c=navy,marker="*",zorder=8)
        if j==0:
            block=next(c for c in sample["edges"] if not c["check"]["ok"])
            x,y=block["check"]["key"]
            ax.scatter(x*T.S,y*T.S,c=red,s=46,marker="x",lw=2,zorder=6)
            ax.annotate("扫体受阻",(x*T.S,y*T.S),xytext=(14,-2),textcoords="offset points",
                        color=red,fontsize=9)
            ax.text(.82,2.085,"上一帧的枢纽",size=9,color=muted)
            ax.scatter(.96,1.92,s=35,ec=muted,fc="white",zorder=6)
        if j==1:
            ax.scatter([.32,.32],[1.68,1.72],s=28,marker="s",ec=[red,teal],fc="white",zorder=7)
            ax.annotate("转向位置",(.32,1.72),xytext=(-15,25),textcoords="offset points",
                color=teal,size=9,arrowprops=dict(arrowstyle="-",color=teal))
            ax.scatter(.96,1.92,s=38,ec=teal,fc="white",zorder=6)
        if j==2:
            ax.scatter(.96,1.92,s=50,c=red,marker="x",lw=2,zorder=7)
            ax.annotate("原枢纽的转向失效",(.96,1.92),xytext=(-23,-40),textcoords="offset points",
                color=red,size=9,arrowprops=dict(arrowstyle="-",color=red))
    handles=[Line2D([],[],color=navy,lw=0,marker="o",label="实测车姿"),
             Line2D([],[],color=navy,lw=0,marker="*",ms=11,label="同一目标"),
             Line2D([],[],color=teal,lw=2.6,label="本帧路径"),
             Line2D([],[],color=red,lw=2.2,ls="--",label="撤销的旧边"),
             Line2D([],[],color="#7892a3",lw=2,ls="--",label="通过复核的旧边")]
    fig.legend(handles=handles,loc="center",bbox_to_anchor=(.5,.367),ncol=5,frameon=False,fontsize=10)
    fig.add_artist(Line2D([.044,.955],[.329,.329],transform=fig.transFigure,color="#c1cdd5",lw=1))
    fig.text(.044,.274,"36 帧    同一个 8 cm 位置桶内",size=13,weight="bold")
    fig.text(.529,.274,"37 帧    两条边共用的 45° 前缘读数下降",size=13,weight="bold")
    for row,(idx,color,verdict) in enumerate(((1,teal,"可右转"),(0,red,"拒绝右转"))):
        y=.193-row*.068
        rect=Rectangle((.044,y),.036,.066,facecolor=color,edgecolor="white",lw=1.5,
                       transform=fig.transFigure)
        fig.add_artist(rect)
        fig.text(.062,y+.032,str(42+idx),ha="center",va="center",size=11,color="white",weight="bold")
        fig.text(.092,y+.032,f"中心 (0.32, {1.68+.04*idx:.2f}) m      90° 得分  {fix['right_scores'][idx]:.6f}",
                 va="center",size=11)
        fig.text(.445,y+.032,verdict,color=color,va="center",ha="right",size=11,weight="bold")
    fig.text(.529,.209,f"第 36 帧    {fix['junction_score']:.6f}",color=teal,size=13,weight="bold")
    fig.text(.719,.209,f"第 37 帧    {new['junction_score']:.6f}",color=red,size=13,weight="bold")
    fig.text(.529,.155,"前缘格 (1.32, 2.28) m 的转向门槛为 0.65。",size=11)
    fig.text(.529,.111,"新路径经过该枢纽附近时保持直行，避开失效转向。",size=11)
    fig.text(.044,.067,"坐标轴单位为米。浅绿为实测支撑，粉色为拒绝区，灰色为缺证。路线依据真实 HT 快照离线重算，已逐帧核对 ROS 状态和动作串。",size=10,color=muted)
    fig.text(.044,.028,"车辆位姿来自记录的轨迹。图中规划路径未被该车辆实际执行。",size=10,color=muted)
    fig.savefig(out)
    plt.close(fig)


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("evidence",type=Path)
    a=p.parse_args()
    trace, layers=gather(a.evidence)
    dest=a.evidence/"navigation"/"repair36_37"
    dest.with_suffix(".json").write_text(json.dumps(trace,allow_nan=False,indent=2))
    draw(trace,layers,dest.with_suffix(".png"))
