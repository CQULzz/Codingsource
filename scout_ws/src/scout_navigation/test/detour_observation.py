"""Chronological, issue-time versus post-motion evidence for an observation detour."""
import argparse
from hashlib import sha256
import json
from math import dist, pi
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np

from diagnose_prefix import zipped,events,GridMap,Odometry,decode_grid,xytheta
from scout_navigation import lattice as T
from scout_navigation.engine import quantize
from scout_navigation.explore import frontier
from scout_navigation.terrain import Mission, world


def audit(folder, original):
    trace={r["stamp_ns"]:r for r in map(json.loads,(folder/"trajectory.jsonl").read_text().splitlines())}
    records={r["stamp_ns"]:r for r in events(folder)}
    names=[original,folder]
    digests=[json.loads((path/"rejection_cdr.json").read_text())["frames"] for path in names]
    status=next(r for r in records.values() if r["status"]=="verified_prefix"
                and r["prefix_source"]=="observation_detour")
    when=status["stamp_ns"]
    times=[stamp for stamp in sorted(records) if stamp<=when]
    matched={name:sum(digests[0][str(t)][name]["sha256"]==digests[1][str(t)][name]["sha256"]
                      for t in times) for name in ("/scout/ht","/scout/odom")}
    changed={name:next((int(t) for t in sorted(set(digests[0]) & set(digests[1]),key=int)
                       if digests[0][t][name]["sha256"]!=digests[1][t][name]["sha256"]),None)
             for name in matched}
    baseline={r["stamp_ns"]:r for r in events(original)}
    assert all(records[t]["word"]==baseline[t]["word"] for t in times if t<when)
    assert not baseline[when]["ok"] and status["ok"]
    report=dict(scope="only archived continuous paired observations before the audit gap",
                through_first_decision=len(times),matched_cdr=matched,first_cdr_difference_ns=changed,
                baseline_status=baseline[when]["status"],goal=status["requested_goal"],
                first_action_change_ns=when,first_target=status["intermediate_target"])
    track=[]
    reached=False
    for i,pair in enumerate(zipped(folder/"rejection_cdr.zip"),1):
        ns=i*100000000
        if ns not in records or ns not in trace:
            break
        packet=decode_grid(pair[GridMap])
        assert int(packet["ns"])==ns
        row=records[ns]
        actual=trace[ns]
        pose=xytheta(pair[Odometry].pose.pose)
        assert dist(pose[:2],(actual["x"],actual["y"]))<1.e-7
        root=(*quantize(pose),row["measured_pose"][3])
        if i==1:
            m=Mission("chronology",root,sim_prior=True,start_xy=(0.,0.))
        m.ingest_ht(packet,task=m.task,parent=m.version,root=root)
        assert len(m.measured_seen)==row["measured_cells"]
        track.append((i,pose[0],pose[1],row["measured_m2"],row["remaining_goal_m"]))
        if ns==when:
            q=status["detour_proof"]
            old_seen=set(m.measured_seen)
            predicted=frontier(m,tuple(q["end"][:2])) - frontier(m,tuple(q["root"][:2]))
            assert len(predicted)==q["novel_frontier"]
            assert not any(xy in m.seen for xy in predicted)
            # Freeze the issue-time area before reading any later packet.
            crop=np.asarray([[2 if (x,y) in m.veto else 1 if (x,y) in m.direct else 0
                              for x in range(-48,95)] for y in range(-30,83)])
            report.update(issue_version=i,issue_pose=pose,issue_area_m2=row["measured_m2"],
                          predicted_on_issue=sorted(predicted),issue_goal_distance_m=row["remaining_goal_m"])
        elif ns>when and not reached and dist(pose[:2],status["intermediate_target"][:2])<1.e-7 and abs(
                T.TH[root[2]]-status["intermediate_target"][2])<1.e-7:
            if abs(abs(pose[2]-status["intermediate_target"][2])-2*pi)>1.e-7 and abs(
                    pose[2]-status["intermediate_target"][2])>1.e-7:
                continue
            delta=set(m.measured_seen)-old_seen
            confirmed=predicted & delta
            report.update(reached_version=i,reached_ns=ns,reached_pose=pose,
                          reached_area_m2=row["measured_m2"],new_measured_cells=len(delta),
                          new_measured_m2=round(len(delta)*T.S*T.S,5),
                          predicted_measured_by_arrival=sorted(confirmed),
                          predicted_hard_by_arrival=sorted(predicted & m.hard),
                          reached_goal_distance_m=row["remaining_goal_m"])
            reached=True
    assert reached
    report.update(last_contiguous_version=len(track),last_measured_m2=track[-1][3],
                  last_pose_xy=track[-1][1:3],last_goal_distance_m=track[-1][4])
    return report,np.array(track),crop


def plot(output,report,tr,crop):
    fig=plt.figure(figsize=(14,7.4),dpi=145,facecolor="white")
    navy,teal,amber,muted="#15334a","#007d70","#b35416","#526879"
    plt.rcParams.update({"font.family":"Noto Sans CJK JP","axes.unicode_minus":False,
                         "font.size":10.5,"text.color":navy,"axes.labelcolor":navy,
                         "xtick.color":muted,"ytick.color":muted})
    left=fig.add_axes([.066,.225,.42,.535])
    right=fig.add_axes([.568,.225,.385,.535])
    i,j=report["issue_version"],report["reached_version"]
    n=len(tr)
    fig.text(.048,.916,"绕行先离目标更远，随后打开了新视野",size=21,weight="bold")
    fig.text(.048,.858,f"Indoor 仿真实体回读与 HT 记录   /   第 {i} 帧起动作分歧   /   仅展示审计连续的前 {n} 帧",size=12,color=muted)
    fig.text(.955,.925,"闭环记录的离线复核",ha="right",size=11,color=muted)
    left.imshow(crop,origin="lower",interpolation="nearest",extent=(-1.94,3.78,-1.22,3.30),
                cmap=ListedColormap(["#e3e9ed","#d2ede5","#ac7270"]),vmin=0,vmax=2)
    left.set(xlim=(-1.8,3.38),ylim=(-.86,2.68),xlabel="x (m)",ylabel="y (m)")
    left.set_title(f"第 {i} 帧决定绕行时，车上已有的观测",loc="left",size=13,pad=13,weight="bold")
    left.plot(tr[:i,1],tr[:i,2],lw=2.5,color=navy,label="绕行前")
    left.plot(tr[i-1:j,1],tr[i-1:j,2],lw=3.2,color=amber,label="实际绕行")
    left.plot(tr[j-1:min(n,j+70),1],tr[j-1:min(n,j+70),2],lw=2.6,color=teal,label="绕行后")
    for index,offset,caption in [(0,(-20,-20),"起点"),(i-1,(-92,10),f"{i} 帧  原版停止"),
                                  (j-1,(7,-30),f"{j} 帧  绕行到位")]:
        xy=tr[index,1:3]
        left.scatter(*xy,s=45,fc="white",ec=navy,lw=1.8,zorder=4)
        left.annotate(caption,xy,xytext=offset,textcoords="offset points",size=10,
                      arrowprops=dict(arrowstyle="-",color=navy))
    left.legend(loc="lower left",ncol=3,fontsize=9,frameon=False)
    right.plot(tr[:,0],tr[:,3],lw=2.6,c=teal)
    right.axvspan(i,j,color="#feead7",zorder=-1)
    right.set_title("历史唯一实测地面面积，不含先验",loc="left",size=13,pad=13,weight="bold")
    right.set(xlabel="仿真回读帧",ylabel="实测面积 (m²)",xlim=(0,n+15),ylim=(0,max(tr[:,3])*1.17))
    right.grid(axis="y",alpha=.25)
    for index,offset in [(i-1,(12,-22)),(j-1,(12,7)),(n-1,(-94,11))]:
        xy=tr[index,[0,3]]
        right.scatter(*xy,c=amber if index<n-1 else teal,s=36,zorder=4)
        right.annotate(f"{index+1} 帧   {xy[1]:.2f} m²",xy,xytext=offset,textcoords="offset points",size=10)
    for a in (left,right):
        a.spines[["top","right"]].set_visible(False)
        a.spines[["left","bottom"]].set_color("#b8c7cf")
    fig.text(.066,.134,"浅绿为当帧实测，灰色为缺证，暗红为拒绝区。轨迹由后续实体回读叠加。",size=9.5,color=muted)
    fig.text(.568,.134,f"绕行段新增 {report['new_measured_m2']:.4f} m²，距终点暂增 {report['reached_goal_distance_m']-report['issue_goal_distance_m']:.3f} m。",size=11,color=amber)
    fig.text(.048,.052,f"截至第 {n} 帧，车辆中心位于 ({tr[-1,1]:.2f}, {tr[-1,2]:.2f}) m，距最终目标尚有 {tr[-1,4]:.2f} m。此段尚未进入狭口，后续采集出现缺口。",size=11,color=muted)
    fig.savefig(output)
    plt.close(fig)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("baseline",type=Path)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    report,tr,crop=audit(a.folder,a.baseline)
    a.output.with_suffix(".json").write_text(json.dumps(report,allow_nan=False,indent=2))
    plot(a.output.with_suffix(".png"),report,tr,crop)
