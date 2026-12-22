"""Validate and render the historic Indoor 390-entity diagnostic. No trial access."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path

BASE=Path(__file__).resolve().parents[3]/"evidence/exploration/path_ticks_receipts"
SOURCE=BASE/"successor_dominance.json"
PIN="192a669e8604cba516b9816300de041b60480e2617637d2f53f57bd64950c01c"
KIND={"any":("任意位置",0),"xy":("同 XY",2),"pose":("同 XY 及航向",3),
      "pose_gear":("同 XY、航向及终挡",4)}
ARM={"approximation":"几何近似","verification":"有向核验"}


def check(value, reason):
    if not value:
        raise ValueError(reason)


def recount(items):
    totals=Counter()
    groups={k:Counter() for k in KIND}
    for b,r in items:
        t,g=r["ticks"],r["union_count"]
        n,a=r["best_single_ticks"],r["best_single_gain"]
        ft,fg=r["first_ticks"],r["first_gain"]
        check((r["extra_ticks"],r["extra_count"])==(t-ft,g-fg) and
              t>ft and g>=fg and t<=150 and (n,a)==tuple(b["best_single"][2:4]),"rate components")
        totals.update(dict(ranked=1, strictly_below_best_rate=int(g*n<a*t),
            same_first=int(r["first"]==b["best_single"][0]),better_than_own_first=int(g*ft>fg*t),
            marginal_better_than_winner=int((g-fg)*n>a*(t-ft))))
        for k,(_,dim) in KIND.items():
            z=r["dominance"][k]
            direct={i:(s[3],s[4]) for i,s in enumerate(b["first_menu"]) if s[3]<=150 and s[4]
                    and s[0][:dim]==r["end"][:dim]}
            dominates=[i for i,(dt,dg) in direct.items() if dt<=t and dg>=g and (dt,dg)!=(t,g)]
            faster=[i for i in dominates if direct[i][0]<t]
            proved=bool(z["union_proof"])
            check(list(direct)==z["available"] and dominates==z["count_dominators"] and
                  faster==z["strictly_faster"] and set(map(int,z["union_proof"]))<=set(dominates)
                  and z["set_dominated"] is (True if proved else None if dominates else False),
                  "wrong distance or heading class")
            groups[k].update(dict(available=int(bool(direct)),dominated_by_count_time=int(bool(dominates)),
                dominated_in_less_time=int(bool(faster)),set_dominated=int(proved),
                set_unknown=int(bool(dominates) and not proved),set_excluded=int(not dominates)))
    return totals,groups


def verify(rows,summary):
    flat,groups=recount(rows)
    check(all(summary[k]==flat[k] for k in summary if k not in KIND),"bad aggregate count")
    for k in KIND:
        check(all(groups[k][name]==n for name,n in summary[k].items()),"bad dominance summary")
    return flat,groups


def render(d):
    bs=d["branches"]
    check([b["version"] for b in bs]==[22,85,196,314],"historical snapshots")
    keys=["separated_pairs","strictly_over_among_all","nominal_pool","shortlist_omissions",
          "attempts","strictly_over_among_offered"]
    table=[]
    totals=Counter()
    for b in bs:
        offered=b["attempted"]
        check(len(offered)==b["attempts"]==min(6,b["nominal_pool"]) and
              len(offered)+b["shortlist_omissions"]==b["nominal_pool"]<=b["separated_pairs"] and
              b["strictly_over_among_offered"]==sum(q["lower_ticks"]>150 for q in offered),"pool")
        for arm in ARM:
            check(Counter(q[arm] for q in offered)==b["counts"][arm],"arm outcomes")
            verify([(b,r) for r in b["ranked"][arm]],b["summary"][arm])
        totals.update({k:b[k] for k in keys})
        table.append([b["version"],*[b[k] for k in keys]])
    table.append(["合计",*[totals[k] for k in keys]])
    report=[]
    def write(line=""):
        report.append(line)
    write("# 单站与双段后继的离线支配核查")
    write()
    write("本表由[只读汇总脚本](../../../src/scout_exploration/test/successor_report.py)从[封存的逐项诊断](successor_dominance.json)生成。"
          "只包含旧 Indoor 三臂的四次非启动选择。共同菜单每版只计一次。未使用新 391 或 1201 帧数据。")
    write()
    write("## 候选与预算")
    write()
    write("全部组合要求首站到后继端口距离超过 0.32 m。原名义代价预筛后得到 proposal_count，再取最多六项。"
          "控制帧下界按同一版的实估首段及第二段的几何下界计算，严格大于 150 才能排除。下界列分别是对应母集的子集。")
    write()
    write("| 版本 | 全部组合 | 其中下界超时 | 名义预筛后 | 未入短名单 | 实际提案 | 其中下界超时 |")
    write("|---|---:|---:|---:|---:|---:|---:|")
    for row in table:
        write("| "+" | ".join(map(str,row))+" |")
    write()
    write("| 版本 | 近似入榜 | 近似超时 | 核验入榜 | 搜索预算耗尽 | 核验通过但超时 |")
    write("|---|---:|---:|---:|---:|---:|")
    for item in [*bs,dict(version="合计",counts=d["counts"])]:
        a,p=(Counter(item["counts"][k]) for k in ARM)
        write(f'| {item["version"]} | {a["ranked"]} | {a["over_horizon"]} | {p["ranked"]} | {p["hybrid_budget"]} | {p["verified_over_horizon"]} |')
    write()
    lower=Counter(d["lower_bound_by_status"]["verification"])
    write(f'短名单下界超时的 {totals["strictly_over_among_offered"]} 项中，实际记录为 {lower["hybrid_budget"]} 项搜索预算耗尽，'
          f'{lower["verified_over_horizon"]} 项核验通过却超时。搜索预算耗尽本身不能证明物理无路。')
    write()
    write("## 首段是否有机会改变")
    write()
    write("先与每版最佳单站作严格速率比较。自身首段是双段的前半段。边际速率取双段新增预测格数除以增加的控制帧数。"
          "选择双段而首段相同也不会改变当次派发。未选中的第二段没有真实执行标签。")
    write()
    write("| 分支 | 入榜双段 | 首段异于冠军 | 胜过自身首段 | 边际速率胜过冠军 | 总速率低于冠军 |")
    write("|---|---:|---:|---:|---:|---:|")
    summary={}
    for arm,name in ARM.items():
        check(Counter(q[arm] for b in bs for q in b["attempted"])==d["counts"][arm] and
              Counter(q[arm] for b in bs for q in b["attempted"] if q["lower_ticks"]>150)==d["lower_bound_by_status"][arm],
              "bad overall outcome")
        seq=[(b,r) for b in bs for r in b["ranked"][arm]]
        s,classes=verify(seq,d["summary"][arm])
        summary[name]=(s,classes)
        write(f'| {name} | {s["ranked"]} | {s["ranked"]-s["same_first"]} | {s["better_than_own_first"]} | {s["marginal_better_than_winner"]} | {s["strictly_below_best_rate"]} |')
    write()
    examples=[(b,r) for b in bs for r in b["ranked"]["verification"] if r["marginal_beats_winner"]]
    check(len(examples)==1,"expected one marginal exception")
    b,r=examples[0]
    write(f'唯一边际速率胜过冠军的核验项在 v{b["version"]}。其首段仅 {r["first_gain"]}/{r["first_ticks"]} 格/帧，'
          f'后继增加 {r["extra_count"]}/{r["extra_ticks"]} 格/帧，总计 {r["union_count"]}/{r["ticks"]}，'
          f'仍低于直达单站 {r["best_single_gain"]}/{r["best_single_ticks"]}。'
          "三臂实走五次选择均下发同一首段，核验组未选择双段，后继兑现没有分母。")
    write()
    write("## 单站能否替代双段")
    write()
    write("每行计满足条件的双段数，每个双段最多计一次。“更快”要求存在该类单站，控制帧严格较少且预测去重格数不少。"
          "集合支配还要求单站的预测格集合包含双段集合，且时间或格数至少一项严格。"
          "证据来自沿途取样位置的包含关系与并集格数。未知表示满足标量条件但不能证明集合关系，排除表示无可替代单站或标量条件不成立。")
    write()
    write("| 分支 | 限制 | 入榜 | 有对应单站 | 更快且格数不减 | 集合支配已证 | 未知 | 排除 |")
    write("|---|---|---:|---:|---:|---:|---:|---:|")
    for name,(s,classes) in summary.items():
        for k,(label,_) in KIND.items():
            z=classes[k]
            write(f'| {name} | {label} | {s["ranked"]} | {z["available"]} | {z["dominated_in_less_time"]} | {z["set_dominated"]} | {z["set_unknown"]} | {z["set_excluded"]} |')
    write()
    certs={(b["version"],r["first"],r["first_ticks"],r["extra_ticks"],r["union_count"],r["word"])
           for b in bs for arm in ARM for r in b["ranked"][arm] if r["dominance"]["any"]["union_proof"]}
    check(len(certs)==1 and all(classes[k]["set_dominated"]==0 for _,classes in summary.values()
                               for k in ("xy","pose","pose_gear")),"unexpected shared certificate")
    v,i,t,extra,g,_=certs.pop()
    write(f'两组各一例集合支配，实为同一条 v{v} 路线。首段 {i} 用 {t} 帧已覆盖全部 {g} 个预测格，'
          f'后继另用 {extra} 帧而没有增加预测格。可替代单站在别处，不能据此宣称到同一后继位置、航向或终挡的单站也能覆盖全部预测格。'
          "本档未保留完整 HT，跨格射线预测无法证明实际新增面积。")
    write()
    write("在 scout_ws 下执行以下命令，第一条从旧回执复算 JSON，第二条重新汇总并逐字核对本文。")
    write()
    fence=chr(96)*3
    write(fence+"bash")
    write("export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1")
    write("nice -n 15 python3 -B src/scout_exploration/test/successor_dominance.py | cmp - evidence/exploration/path_ticks_receipts/successor_dominance.json")
    write("nice -n 15 python3 -B src/scout_exploration/test/successor_report.py | cmp - evidence/exploration/path_ticks_receipts/successor_dominance.md")
    write(fence)
    return "\n".join(report)


if __name__=="__main__":
    data=SOURCE.read_bytes()
    check(sha256(data).hexdigest()==PIN,"wrong archive")
    print(render(json.loads(data)))
