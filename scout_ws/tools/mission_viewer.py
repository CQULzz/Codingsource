#!/usr/bin/env python3
"""Build a self-contained, read-only Scout simulation replay from two closed JSONL files.

The physical feedback clock is authoritative. Audit messages describe one instant
only; a plan never supplies a missing position, measurement or movement.
"""
import argparse
from collections import defaultdict
from hashlib import sha256
import json
import math
from pathlib import Path
import sys

STEP = 100_000_000  # scout_sim execute_path.py, simulation nanoseconds
TOPICS = {"points": "点云", "odom": "里程", "ht": "HT", "elevation": "高程",
          "path": "局部路径", "global_path": "全局路径", "navigation_status": "规划状态",
          "untraversed": "未驶区域", "execution_status": "执行状态", "goal": "目标"}


def number(x):
    return type(x) in (int, float) and math.isfinite(x)


def integer(x):
    return type(x) is int and x >= 0


def triple(a):
    return list(a[:3]) if isinstance(a, list) and len(a) >= 3 and all(map(number, a[:3])) else None


def same_pose(p, q):
    """Compare map XY and wrapped yaw. Status and ROS pose summaries use different layouts."""
    return bool(p and q and math.dist(p[:2], q[:2]) <= 1e-5 and
                abs(math.remainder(p[2]-q[2], math.tau)) <= 1e-5)


def map_pose(message, xyz_key, yaw_key):
    if not message or message.get("frame") != "map":
        return None
    xyz, yaw = triple(message.get(xyz_key)), message.get(yaw_key)
    return [*xyz[:2], yaw] if xyz and number(yaw) else None


def route_evidence(nav, n, path, goal, warnings):
    """Only the same-stamp status, /goal and Path may identify an approved endpoint."""
    if not nav:
        return
    published = map_pose(goal, "xyz", "yaw")
    if goal and n["target"]:
        if same_pose(published, n["target"]):
            n["published"] = published
        else:
            warnings.append("发布目标与规划姿态未对齐，未标目标")
    local = nav.get("intermediate_target")
    prefix = nav.get("intermediate") is True or local is not None or n["status"] == "verified_prefix"
    if not prefix and (n["arrived"] or nav.get("intermediate") is not False or
                       n["status"] not in ("verified", "revalidated")):
        return
    stamp = nav["stamp_ns"]
    endpoint = triple(local) if prefix else n["final"]
    reason = ""
    if (n["ok"] is not True or nav.get("intermediate") is not prefix or
            n["status"] not in ("verified_prefix" if prefix else "verified", "revalidated") or
            (n["status"] == "revalidated" and nav.get("revalidated") is not True) or n["arrived"] or
            any(not integer(nav.get(k)) or nav[k] != stamp for k in ("map_ns", "plan_ns")) or
            not same_pose(endpoint, triple(nav.get("planned_end")))):
        reason = "状态、图戳或计划末姿不一致"
    elif not same_pose(n.get("published"), n["final"]):
        reason = "缺同戳且一致的 /goal 与最终目标"
    elif (not path or not integer(path.get("poses")) or path["poses"] < 1 or
          not integer(nav.get("path_poses")) or path["poses"] != nav["path_poses"] or
          not number(path.get("length_xy_m")) or path["length_xy_m"] < 0 or
          "path_m" not in n or abs(path["length_xy_m"] - n["path_m"]) > 1e-5):
        reason = "Path 摘要缺失或姿数、长度不符"
    elif not same_pose(map_pose(path, "start", "start_yaw"), triple(nav.get("measured_pose"))):
        reason = "Path 起姿与当前实姿未对齐"
    elif not same_pose(map_pose(path, "end", "end_yaw"), endpoint):
        reason = "Path 末姿与规划终点未对齐"
    elif (math.dist(path["start"][:2], endpoint[:2]) > path["length_xy_m"] + 1e-5 or
          (path["poses"] == 1 and not same_pose(nav["measured_pose"], endpoint))):
        reason = "Path 长度或姿数无法到达所记末姿"
    if reason:
        warnings.append(reason + ("，未标局部站" if prefix else "，未标整路"))
        return
    if prefix:
        n["local"] = endpoint
        n["localSource"] = string(nav.get("prefix_source"))
        n["localXY"] = math.dist(endpoint[:2], nav["measured_pose"][:2]) <= 1e-5
        n["localAligned"] = same_pose(endpoint, nav["measured_pose"])
    else:
        n["fullRoute"] = True


def string(x):
    return x[:160] if isinstance(x, str) else ""


def unique_keys(pairs):
    result = {}
    for k, v in pairs:
        if k in result:
            raise ValueError("JSON 键重复")
        result[k] = v
    return result


def rows(path, digests, name):
    if not path.is_file():
        raise ValueError(f"{path} 不是普通文件")
    digest = sha256()
    with path.open("rb") as f:
        for i, data in enumerate(f, 1):
            digest.update(data)
            if not data.strip():
                continue
            try:
                row = json.loads(data.decode("utf-8"), object_pairs_hook=unique_keys,
                                 parse_constant=lambda _: None)
                if not isinstance(row, dict):
                    raise ValueError("每行需为 JSON 对象")
            except (ValueError, RecursionError) as ex:
                raise ValueError(f"{path.name} 第 {i} 行无效，{ex}") from ex
            yield i, row
    digests[name] = digest.hexdigest()


def audit(events, digests):
    by_time = defaultdict(dict)
    scenes = set()
    dropped = 0
    for _, event in rows(events, digests, "events"):
        key = event.get("topic")
        if not isinstance(key, str) or key not in TOPICS:
            continue  # Marker arrays have no usable header stamp. Never guess one.
        body = event.get("result") if key in ("navigation_status", "execution_status") else event
        if not isinstance(body, dict) or not integer(body.get("stamp_ns")):
            dropped += 1
            continue
        group = by_time[body["stamp_ns"]]
        if key == "execution_status":
            # Several reports at a single stamp are normal. The physical row supplies the step.
            if string(body.get("scene")):
                scenes.add(string(body["scene"]))
            group[key] = group.get(key, 0) + 1
        elif key in group:
            group[key] = None  # Ambiguous duplicate. Never select whichever arrived last.
        else:
            group[key] = body
    if len(scenes) > 1:
        raise ValueError("同一日志出现多个场景，请分开导出")
    return by_time, next(iter(scenes), ""), dropped


def checked_status(group, stamp, pose, warnings):
    nav = group.get("navigation_status")
    if nav is None:
        return {}
    if nav.get("plan_ns", stamp) != stamp or nav.get("map_ns", stamp) != stamp:
        warnings.append("图戳或计划戳不符，未采用规划摘要")
        return {}
    if not integer(nav.get("version")) or nav["version"] < 1:
        warnings.append("规划版本无效")
        return {}
    p = triple(nav.get("measured_pose"))
    if p and (math.dist(p[:2], pose[:2]) > 1e-5 or abs(math.remainder(p[2]-pose[2], math.tau)) > 1e-5):
        raise ValueError(f"{stamp} ns 的规划实姿与实体不同，请核对是否同一场")
    return nav


def summarize(nav):
    hand = nav.get("handoff")
    hand = hand if isinstance(hand, dict) else {}
    phase = string(hand.get("phase"))
    if not phase:
        phase = "exploration" if "decision_id" in nav or "goal_type" in nav else "navigation"
    record = {"version": nav["version"], "phase": phase, "status": string(nav.get("status")),
              "ok": nav.get("ok") if type(nav.get("ok")) is bool else None,
              "target": triple(nav.get("target")), "final": triple(nav.get("final_goal")),
              "arrived": nav.get("at_final_goal") is True,
              "switch": hand.get("return_trigger_ns") == nav["stamp_ns"] and phase == "return_home",
              "newDecision": nav.get("decision_version") == nav["version"] and
                             nav.get("decision_status") == "selected"}
    for key in ("measured_m2", "untraversed_m2", "path_m", "path_poses", "decision_id",
                "swept_prior_cells", "prior_cells"):
        v = nav.get(key)
        if number(v) and v >= 0:
            record[key] = v
    if record["switch"] and integer(hand.get("start_ns")):
        record["elapsed"] = (nav["stamp_ns"] - hand["start_ns"]) / 1e9
    return record


def build(events, trajectory):
    hashes = {}
    by_time, scene, dropped = audit(events, hashes)
    frames, marks = [], []
    known = {}
    last_stamp = None
    last_version = 0
    last_nav = {}
    previous_state = None
    distance = reverse = 0.
    still = 0
    for line, row in rows(trajectory, hashes, "trajectory"):
        time = row.get("stamp_ns")
        pose = triple([row.get(k) for k in ("x", "y", "yaw")])
        if not integer(time) or not pose:
            raise ValueError(f"实体回读第 {line} 行缺少有效 stamp_ns 或 x、y、yaw")
        if last_stamp is not None and time <= last_stamp:
            raise ValueError(f"实体回读第 {line} 行时间重复或倒序")
        warnings = []
        group = by_time.pop(time, {})
        for key in TOPICS:
            if key in group and group[key] is None:
                warnings.append(TOPICS[key]+"摘要重复，未采用")
        od = group.get("odom")
        if od and triple(od.get("xyz")) and math.dist(od["xyz"][:2],pose[:2]) > 1e-5:
            raise ValueError(f"{time} ns 的里程位置与实体不同，请核对是否同一场")
        if od and od.get("frame") != "map":
            raise ValueError("仅支持 map 世界坐标系")
        nav = checked_status(group, time, pose, warnings)
        if nav and nav["version"] <= last_version:
            raise ValueError(f"{time} ns 规划版本重复或倒序，请检查混合日志")
        n = summarize(nav) if nav else {}
        if nav:
            last_version = nav["version"]
        index = len(frames)
        gap = last_stamp is not None and time-last_stamp != STEP
        if gap:
            warnings.append("回读时间不连续，轨迹在此断开")
        cmd = [row.get(k) if number(row.get(k)) else None for k in ("signed_m", "turn_rad")]
        src = row.get("source_version")
        ack, plan = row.get("nav_ack_ns"), row.get("source_plan_ns")
        linked = False
        source = None
        if index:
            if gap:
                still = 0
            else:
                step = math.dist(frames[-1]["pose"][:2], pose[:2])
                turn = math.remainder(pose[2] - frames[-1]["pose"][2], math.tau)
                still = still+1 if step < 2e-7 and abs(turn) < 2e-7 else 0
                distance += step
                if cmd[0] is not None and cmd[0] < 0:
                    reverse += step
            if None in cmd:
                warnings.append("动作量未记全")
            if not gap and integer(ack) and ack == plan == last_stamp and integer(src):
                prev = frames[-1].get("nav") or {}
                if prev and prev.get("version") == src:
                    source = index-1
                    linked = True
                    if prev.get("ok") is False and any(c is not None and abs(c)>1e-8 for c in cmd):
                        warnings.append("来源判拒与非零指令并存")
            if not linked:
                warnings.append("上拍控制来源未完整对齐")
            receipt = row.get("source_status")
            if isinstance(receipt, dict) and (receipt.get("version") != src or receipt.get("stamp_ns") != ack or
                    (linked and any(receipt.get(k) != last_nav.get(k) for k in
                                  ("status", "ok", "target", "path_poses", "measured_m2",
                                   "intermediate", "intermediate_target", "planned_end", "final_goal")))):
                warnings.append("执行侧签收与规划摘要不符")
                source = None
        path = group.get("path")
        if path and nav and path.get("poses") != nav.get("path_poses"):
            warnings.append("局部路径姿态数与规划摘要不符")
        route_evidence(nav, n, path, group.get("goal"), warnings)
        missing = [k for k in TOPICS if not group.get(k) and (k != "goal" or n.get("target"))]
        f = dict(stamp=str(time), seconds=(time-int(frames[0]["stamp"]))/1e9 if frames else 0,
                 pose=pose, nav=n or None, missing=missing, warnings=warnings,
                 pathCount=path["poses"] if path and integer(path.get("poses")) else None,
                 state=string(row.get("state")), command=cmd if index else None, source=source,
                 ack=str(ack) if integer(ack) else None, plan=str(plan) if integer(plan) else None,
                 sourceVersion=src if integer(src) else None, distance=distance, reverse=reverse, gap=gap, still=still)
        if number(row.get("z")):
            f["z"] = row["z"]
        frames.append(f)

        def mark(label):
            marks.append([index, label])

        if index == 0:
            mark("首帧")
        # This is solely the physical rectangle, not the enlarged planning footprint.
        if n.get("prior_cells", 0) and "outside" not in known:
            x, y, yaw = pose
            c, a = math.cos(yaw), math.sin(yaw)
            nearest = math.hypot(max(0., abs(c*x+a*y)-.465), max(0., abs(c*y-a*x)-.350))
            if nearest > 3.:
                mark("车框在圈外")
                known["outside"] = True
        if n:
            prev = (frames[index-1]["nav"] or {}) if index and not gap else {}
            if n.get("local"):
                if not same_pose(n["local"], known.get("local")):
                    known["station"] = known.get("station", 0) + 1
                known["local"] = n["local"]
                n["station"] = known["station"]
                if not same_pose(n["local"], prev.get("local")):
                    mark("局部站 " + str(n["station"]))
            if prev.get("local") and n.get("fullRoute") and same_pose(n["final"], prev["final"]):
                n["resumed"] = True
                mark("重接整路")
            if (source is not None and prev.get("local") and same_pose(pose, prev["local"])
                    and not same_pose(frames[source]["pose"], prev["local"])):
                f["metStation"] = prev["station"]
            if n["switch"]:
                mark("定时返航")
            elif n["newDecision"]:
                mark("探索选点" if not known.get("decision") else "探索换站")
                known["decision"] = True
            elif n.get("target") and n["target"] != known.get("goal"):
                mark("目标变化" if "goal" in known else "给定目标")
            if n.get("target"):
                known["goal"] = n["target"]
            if n["arrived"] and not known.get("arrived"):
                mark("初姿达标" if n["phase"] == "return_home" else "终姿达标")
            if n["ok"] is False and known.get("ok") is not False:
                mark("未核准")
            if n["ok"] is True and known.get("ok") is False:
                mark("重新核准")
            known.update(arrived=n["arrived"], ok=n["ok"])
        if f["state"] == "reached" and previous_state != "reached":
            mark("段末回读")
        if index and cmd[0] is not None and cmd[0] < -1e-8 and "reverse" not in known:
            mark("首次倒行")
            known["reverse"] = True
        previous_state = f["state"]
        last_stamp, last_nav = time, nav
    if not frames or not any(f["nav"] for f in frames):
        raise ValueError("两份日志没有可匹配的实体和规划时刻")
    marks.append([len(frames)-1, "末帧"])
    frames[-1]["tail"] = not frames[-1]["nav"] and "path" in frames[-1]["missing"]
    # Engine binds the simulation prior to the map origin, even for a partial log.
    prior = [0., 0.] if (frames[0]["nav"] or {}).get("prior_cells",0) > 0 else None
    return {"frames":frames, "marks":marks, "scene":scene, "prior":prior, "hashes":hashes,
            "topics":TOPICS, "orphanStamps":[str(k) for k in sorted(by_time)], "unstamped":dropped}


def render(data):
    # Data is inert JSON. Escape HTML delimiters, including a literal script end tag.
    payload = json.dumps(data, ensure_ascii=True, allow_nan=False, separators=(",",":"))
    payload = payload.replace("<", r"\u003c").replace(">", r"\u003e").replace("&", r"\u0026")
    template = Path(__file__).with_suffix(".html").read_text(encoding="utf-8")
    if template.count("@@SCOUT_DATA@@") != 1:
        raise ValueError("查看器模板无效")
    return template.replace("@@SCOUT_DATA@@", payload)


def main(argv=None):
    cli = argparse.ArgumentParser(description="从已结束的 Scout 仿真日志生成离线复盘页。仅供查看，不代替 check_mission.py。")
    cli.add_argument("--events", type=Path, required=True, help="record 输出的 JSONL")
    cli.add_argument("--trajectory", type=Path, required=True, help="sim_record_dir/trajectory.jsonl")
    cli.add_argument("--output", type=Path, required=True, help="新的 .html 文件，父目录须已存在")
    args = cli.parse_args(argv)
    try:
        if args.output.suffix.lower() != ".html":
            raise ValueError("输出文件名须以 .html 结尾")
        if args.output.exists() or args.output.is_symlink():
            raise ValueError("拒绝覆盖已有文件或链接")
        data = build(args.events, args.trajectory)
        body = render(data)
        with args.output.open("x", encoding="utf-8") as stream:
            stream.write(body)
    except (OSError, ValueError, OverflowError, RecursionError) as exc:
        print(f"无法生成复盘页，{exc}", file=sys.stderr)
        return 2
    print(f"{args.output}  实体回读 {len(data['frames'])}，同戳规划 {sum(bool(f['nav']) for f in data['frames'])}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
