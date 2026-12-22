#!/usr/bin/env python3
"""Render the frozen straight-line ODE and historic HT comparison to stdout."""
import hashlib
import json
import math
from pathlib import Path

WS = Path(__file__).resolve().parents[3]
BASE = WS / "evidence/garage/ode_02"
REPORT_SHA = "194df2c332baa186ddb370c0223982d0f593640e92bf7bd5e4eeb9605bed7217"
MODES = ("sdf", "iso04", "iso08")
ARMS = ((1, 1), (-1, 1), (1, -1), (-1, -1))


def read(path, expected):
    content = path.read_bytes()
    if hashlib.sha256(content).hexdigest() != expected:
        raise ValueError(f"输入与冻结文件不符 {path}")
    return json.loads(content)


def check(ok):
    if not ok:
        raise ValueError("数据不符合本表引用的试验版本或判据")


def load():
    report = read(BASE / "report.json", REPORT_SHA)
    hashes = {Path(k).name: v for k, v in report["sources_sha256"].items()}
    path = WS / "evidence/perception/garage_transit_geometry_03.json"
    ht = read(path, hashes[path.name])
    groups = {}
    for key, count, passed in (("controls", 4, 4), ("common", 12, 12), ("near", 12, 6)):
        stage = report["stages"][key]
        path = BASE / f"{key}_verified.json"
        verified = read(path, hashes[path.name])
        records = {r["case"]["name"]: r for r in verified["records"]}
        check(len(records) == len(stage["rows"]) == count and stage["strict_pass"] == passed)
        groups[key] = {}
        for row in stage["rows"]:
            rec = records[row["name"]]
            case = rec["case"]
            check(row["strict_dynamics"] == rec["dynamics_passed"] == all(rec["criteria"].values()))
            check(row["unmet"] == rec["unmet"])
            if key == "controls":
                check(row["strict_dynamics"])
                continue
            head, gear = case["heading"], case["gear"]
            direction = head * gear
            check((head, gear, direction) == (row["heading"], row["gear"], row["motion_sign_y"]))
            check(direction * (case["y1"] - case["y0"]) > 0)
            check(row["geometry"] and rec["geometry_passed"] and row["within_prequalified_brake_strip"])
            check(row["core_complete_at_speed"] and row["rest_criteria_met"] and row["crossed_s"] <= 16)
            check(row["peak_reverse_before_first_crossing_m"] == row["core_motion_max_backslide_m"] == 0)
            check(row["max_chassis_depth_m"] == row["steep_contact_peak_N"] == 0)
            check(row["backslide_by_2s_after_zero_m"] <= .001 and row["dwell_after_zero_s"] >= 2)
            check(row["signed_creep_y_over_2s_m"] > 0)
            if key == "near":
                check(sorted(rec["core_y_m"]) == [45.4, 45.52])
                check(case["x"] == 38.72 and sorted([case["y0"], case["y1"]]) == [44.4, 46.52])
            else:
                check(case["x"] == 40 and sorted([case["y0"], case["y1"]]) == [42.72, 45.28])
            if key == "near" and direction < 0:
                check(row["unmet"] == ["no_backslide"] and row["over_1mm_after_zero_command_s"] > 2)
            else:
                check(row["strict_dynamics"] and row["first_over_1mm_s"] is None)
            groups[key][head, gear, case["mode"]] = row
    fronts = sorted((e for e in ht["rows"] if e["geometry_both_clear"]), key=lambda e: e["garage_xy_m"])
    check(len(fronts) == 3)
    for edge, ref in zip(fronts, report["posthoc_selection"]):
        check(all(edge[k] == value for k, value in ref.items()))
        check(len(edge["events"]) == len(ht["sources"]) == 20)
        check({e["sha256"] for e in edge["events"]} == set(ht["sources"]))
        for event in edge["events"]:
            f = event["front"]
            check([p["channel"] for p in f] == [2, 2, 6, 6])
            check(event["down"] == min(p["score"] for p in f[:2]) >= .5)
            check(event["up"] == min(p["score"] for p in f[2:]) < .5)
            check(min(p["swap_channel_only"] for p in f) >= .5)
    return groups, fronts, hashes


def line(*values):
    print("| " + " | ".join(map(str, values)) + " |")


def header(*values):
    line(*values)
    line(*(["---"] * len(values)))


def span(values, digits=3):
    nums = list(values)
    a, b = (f"{x:.{digits}f}" for x in (min(nums), max(nums)))
    return a if a == b else a + "–" + b


def arm(h, g):
    return ("+Y" if h > 0 else "−Y", "前进" if g > 0 else "倒车", "下坡 +Y" if h * g > 0 else "上坡 −Y")


def main():
    groups, fronts, hashes = load()
    near = list(groups["near"].values())
    common = list(groups["common"].values())
    uphill = [r for r in near if r["motion_sign_y"] < 0]
    print("""# Garage 四组合复核

**24 次坡道试验全部按规定速度驶过各自核心、越过整段终点并满足末速条件。共同段严格通过 12/12，近墙段严格通过 6/12。** 近墙的 6 次失败均在上坡停车后，唯一未过项为回滑超过 1 mm。几何两段均通过 12/12。另有平地前进、倒车和坡上两朝向沉降共 4/4 通过，单列于对照文件。

## 近墙段的车头与行驶方向

世界 x=38.72 m，y=44.40 ↔ 46.52 m。核心为 y=45.40 ↔ 45.52 m，两侧各留 1 m。下表每行含三种接触配置。HT 列只对照历史地图中该车头的**前进**判定，倒车没有独立 HT 判定。""")
    print()
    header("车头", "档位", "实际行驶", "历史 HT 前进门", "核心 / 越端 / 几何", "严格通过", "18 s 内最大回滑 mm")
    for h, g in ARMS:
        rows = [groups["near"][h, g, m] for m in MODES]
        ht_label = ("过" if h > 0 else "未过") if g > 0 else "倒车未采"
        line(*arm(h, g), ht_label, "3/3 · 3/3 · 3/3", f"{sum(r['strict_dynamics'] for r in rows)}/3",
             span(1000 * r["max_backslide_after_settlement_m"] for r in rows))
    print("""
车头 −Y 的前进门低于 0.50。车头保持 −Y 改为倒车下坡，三次严格通过。车头 +Y 倒车上坡则三次回滑超限。**历史低分对应车头 −Y 的前缘，回滑超限对应近墙段向 −Y 上坡停车**。本例不足以说明低分能预测车辆无法通过。

## 原始 HT 对应范围

同一批历史双轨迹 20 张 HT 上，对连续三条 4 cm 边分别取两端前缘较低分。各边共用帧与端点。每张图均有直接支撑，未借用起点先验。""")
    print()
    header("世界 y 区间 m", "+Y 前进，通道 2", "−Y 前进，通道 6", "固定各自前缘仅换通道，过门帧数")
    for e in fronts:
        y = e["garage_xy_m"][1]
        line(f"{y:.2f}–{y+.04:.2f}", span(e["down_range"], 6), span(e["up_range"], 6),
             " / ".join(f"{n}/20" for n in e["swapped_channel_passes_per_front"]))
    print("""
两车头前缘分别偏移 +0.48 和 −0.48 m，转向对比同时改变取样位置与方向通道。原图是事后筛查，未重建历史锁存。结论只涉及上述 12 cm，不能外推至整段、倒车或 ODE 过程中的新观测。原图哈希和帧号见[感知逐帧记录](../../perception/garage_transit_geometry_03.json)的 `sources` 与 `rows[].events`。

## 全部试验与等时诊断

每格独立初始化一次，行程中不重设位姿。共同段为 x=40 m、y=42.72 ↔ 45.28 m。sdf 采用历史模型轴向/滚向摩擦系数 0.1/0.8、滑移项 0.03/0。iso04 和 iso08 分别设为均向 0.4 和 0.8，滑移项均清零，配置间同时存在摩擦方向性和滑移项差别。

原判据保留 2 s 沉降、0.20 m/s 巡航、核心速度 0.18–0.22 m/s、16 s 内越端、终点外 0–150 mm 停车、沉降后最大回滑 ≤1 mm，统一在 18 s 截止。末 0.5 s 的速度与角速门分别为 0.01 m/s 和 0.03 rad/s，允许更慢的蠕动。所有试验核心内和首次越端前的最大回滑均为零。

时间以试验起点为零。归零指速度指令归零。等时列取归零后 2 s 内的最大回滑和同期世界 Y 净漂移，均以 mm 表示。全程列取原判定期最大回滑。末余量是截止时沿行驶方向越过终点的距离。破折号表示未超过 1 mm。""")
    for key, title in (("near", "近墙 2.12 m"), ("common", "共同段 2.56 m")):
        print(f"\n### {title}\n")
        header("车头", "档位", "行驶", "配置", "核心速度 m/s", "越端 s", "归零 s", "归零后时长 s", "等时回滑 mm", "等时 ΔY mm", "全程回滑 mm", "首次超限 s", "末余量 mm", "严格")
        for h, g in ARMS:
            for m in MODES:
                r = groups[key][h, g, m]
                t = r["first_over_1mm_s"]
                line(*arm(h, g), m, span(r["core_speed_m_s"], 6),
                     *(f"{r[k]:.3f}" for k in ("crossed_s", "stop_command_zero_s", "dwell_after_zero_s")),
                     *(f"{1000*r[k]:.3f}" for k in ("backslide_by_2s_after_zero_m", "signed_creep_y_over_2s_m", "max_backslide_after_settlement_m")),
                     "—" if t is None else f"{t:.3f}", f"{1000*r['final_beyond_m']:.3f}",
                     "通过" if r["strict_dynamics"] else "回滑超限")
    print(f"""
近墙上坡归零后观察 {span(r['dwell_after_zero_s'] for r in uphill)} s，共同段上坡观察 {span(r['dwell_after_zero_s'] for r in common if r['motion_sign_y'] < 0)} s。近墙上坡在归零后 {span(r['over_1mm_after_zero_command_s'] for r in uphill)} s 首次超限。相同 2 s 内最大回滑为近墙 {1000*max(r['backslide_by_2s_after_zero_m'] for r in near):.3f} mm、共同段 {1000*max(r['backslide_by_2s_after_zero_m'] for r in common):.3f} mm。两方向都有向 +Y 的微漂，只有上坡时与行驶方向相反。等时比较仅供事后诊断，未经延长的共同段不能判断更长停车表现，原六次失败保留。

## 近墙段接触与制动

核心轮载列为四轮各自时间均值的范围。滑移为各轮绝对滑移速度 P95 的轮间最大值，按纵向/轴向列出。功率是核心四轮合计平均机械功率，负值表示吸能。减速期均矩为四轮各自带符号的平均力矩范围，吸能峰矩取单轮吸能力矩的最大绝对值，吸能为四轮总量。上坡减速期吸能为零，轮端仍有力矩。低载为沉降后任一轮载荷 ≤1 N 的最长连续时间。""")
    print()
    header("车头", "档位", "行驶", "配置", "轮载 N", "滑移 mm/s", "功率 W", "减速期均矩 N·m", "吸能峰矩 N·m", "制动吸能 J", "最低加载率 %", "低载 ms", "横漂峰值 mm")
    for h, g in ARMS:
        for m in MODES:
            r = groups["near"][h, g, m]
            line(*arm(h, g), m, span(r["core_mean_normal_N"], 1),
                 " / ".join(f"{v*1000:.4f}" for v in r["core_slip_p95_max_per_wheel_m_s"]),
                 f"{r['core_mean_total_motor_power_W']:+.3f}",
                 span(r["brake_signed_torque_mean_Nm"]),
                 f"{max(map(abs, r['brake_peak_absorbing_torque_Nm'])):.3f}", f"{r['brake_absorbed_J']:.3f}",
                 f"{100*r['wheel_contact_min_fraction']:.3f}", f"{1000*r['longest_low_load_s']:.2f}",
                 f"{1000*r['peak_abs_lateral_m']:.4f}")
    def lower_mm(part):
        return math.floor(1e5 * min(r["static_mesh_separation_lower_m"][part] for r in near)) / 100
    print(f"""
近墙最低单轮有效加载率 {100*min(r['wheel_contact_min_fraction'] for r in near):.3f}%，连续低载最长 {1000*max(r['longest_low_load_s'] for r in near):.1f} ms，分别满足 ≥95% 和 ≤100 ms。短时低载仍存在。底盘接触深度与陡面载荷峰值均为零。原生网格复核的非路面净空下界为加 2 cm 余量的整车 {lower_mm('padded'):.2f} mm、轮胎外廓 {lower_mm('tread'):.2f} mm。扫体按记录姿态及插值计算，几何覆盖与接触受力分开判定。

轮载来自 ODE 约束反馈，静置总载荷相对估计法向重量偏差约 {100*sum(r['rest_relative_load_error'] for r in near)/len(near):.1f}%。参数未经实车标定。每格只有一次确定性仿真，不能据此推断实车通过率或认定动力学闭环导航已通过。

## 复核

在 `scout_ws` 目录执行 `nice -n 15 python3 -IBS experiments/garage/ode_reference/table.py | cmp - evidence/garage/ode_02/FOUR_ARMS.md`。脚本核对冻结摘要和四份输入的 SHA-256，逐案交叉核对原判定，并核对感知报告中的各帧前缘分数。原始 CDR 和接触时序不在本脚本中重算。
""")
    for name, digest in [("report.json", REPORT_SHA)] + [(f"{k}_verified.json", hashes[f"{k}_verified.json"]) for k in ("controls", "common", "near")] + [("garage_transit_geometry_03.json", hashes["garage_transit_geometry_03.json"])]:
        print(f"- `{name}`  `{digest}`")


if __name__ == "__main__":
    main()
