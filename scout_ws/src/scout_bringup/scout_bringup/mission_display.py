"""Read-only RViz annotations from actual navigation reports and global route poses."""
from collections import Counter, deque
import math

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


ACTIONS = {"F": "前进", "R": "倒车", "+": "左转", "-": "右转", "W": "等待"}
METHODS = {"primitives": "运动基元", "hybrid": "Hybrid A*", "direction_probe": "方向探测",
           "sensor_probe": "雷达换位"}
PREFIX = {"observation_detour": "绕行观察", "direction_probe": "方向探测",
          "sensor_probe": "雷达换位", "measured_hub": "实测枢纽", "prior_boundary": "先验边界"}
REASON = {"unknown": "缺少地面支撑", "obstacle": "障碍或质量否决", "hard_obstacle": "硬障碍否决",
          "direction": "方向分数不足", "latched_low": "历史方向低分", "no_score": "缺少方向评分",
          "no_return_or_successor": "未核准回撤或后继", "no_reversible_exit": "未核准回撤",
          "hybrid_budget": "Hybrid A* 达上限", "edge_budget": "连边搜索达上限",
          "astar_budget": "路网搜索达上限", "unsupported_pose": "目标位姿不受支持",
          "unsafe_ingress": "接入未通过", "unsafe_egress": "终姿连接未通过",
          "no_verified_prefix": "无可用观察段", "goal_hard_obstacle": "目标包络被硬障碍否决",
          "no_candidate": "无连接候选", "input_rejected": "输入被拒绝",
          "waiting_goal": "等待选择目标", "no_verified_hub": "无核验通过的枢纽",
          "cooldown": "等待候选解除冷却", "no_verified_service": "未核准探索首段",
          "no_predicted_frontier": "未找到可观测前沿", "no_verified_return": "回撤未通过",
          "unsafe_root": "当前姿态未通过"}


def exploration_lines(row):
    """Decision counts are anchored to the choice version, even during a long leg."""
    if "decision_version" not in row:
        return []
    choice = row.get("exploration_choice") or {}
    audit = choice.get("route_audit") or {}
    n = row.get("exploration_candidates")
    line = f"决策 v{row['decision_version']}"
    if n is not None:
        line += f"   ·   候选 {n} 姿态"
    root = audit.get("menu", {}).get("root")
    if root and "failures" in audit:
        failed = [f for f in audit["failures"] if f.get("start") == root]
        capped = sum(f["status"].endswith("_budget") for f in failed)
        if capped:
            line += f"   ·   首段超限 {capped}"
        elif failed:
            line += f"   ·   首段未核准 {len(failed)}"
    lines = [line]
    relay = row.get("relay")
    if row.get("goal_type") == "relay" and relay:
        active = relay["ticks"]
        pending = relay["left_ticks"]
        new = row.get("relay_measured_since_dispatch")
        lines.append(f"中继首段 {active} 拍  ·  余段 {pending} 拍未发")
        lines.append(f"预测新增  本段 {relay['local_gain']} 格  ·  全程 {relay['whole_gain']} 格")
        if new is not None:
            lines.append(f"本段以来实测新增  {new} 格")
        return lines
    if not choice:
        return lines
    follow = row.get("successor")
    if follow and follow.get("target"):
        xy = follow["target"]
        tag = "已核验" if follow.get("verified") else "仅估计"
        lines.append(f"后继设想  ({xy[0]:.2f}, {xy[1]:.2f})  ·  {tag}未下发")
    elif row.get("continuation_trials"):
        checked = row.get("verified_continuations")
        label = f"后继核验 {checked}/{row['continuation_trials']}" if checked is not None else "后继已尝试"
        if "verified_in_budget" in audit:
            label += f"   限内 {audit['verified_in_budget']}"
        lines.append(label + "   ·   选单站")
    elif choice.get("policy") == "approx_path_ticks":
        count = sum(bool(c[1]) for c in audit.get("ordered", []))
        lines.append(f"近似后继入选排序 {count}   ·   选单站")
    elif row.get("bootstrap"):
        lines.append("启动观察段   ·   选单站")
    else:
        lines.append("选单站   ·   无后继下发")
    return lines


class MeasuredHistory:
    """Bounded 60 s strip chart, binned by observation stamp, with no interpolation."""
    def __init__(self):
        self.samples = deque(maxlen=601)

    def update(self, row):
        if "goal_type" not in row and not (row.get("handoff") or {}).get("phase"):
            self.samples.clear()
            return
        if row.get("measured_m2") is None:
            return
        t = row["stamp_ns"]
        if self.samples and t < self.samples[-1][0]:
            self.samples.clear()
        if self.samples and t == self.samples[-1][0]:
            self.samples.pop()
        self.samples.append((t, row["measured_m2"]))
        while self.samples[0][0] < t-60_000_000_000:
            self.samples.popleft()

    def columns(self, n=32):
        if not self.samples:
            return []
        start, stop = self.samples[0][0], self.samples[-1][0]
        span = stop-start
        bins = [None]*min(n, 1 + span//100_000_000)
        for t, value in self.samples:
            # Rightmost observed value per time bin. Empty bins stay empty.
            bins[((t-start)*(len(bins)-1)+span//2)//max(span, 1)] = value
        return bins

    def chart(self):
        if not self.samples:
            return ""
        (t0, first), (t1, last) = self.samples[0], self.samples[-1]
        bins = self.columns()
        ceiling = max(10, 10*math.ceil(max(v for v in bins if v is not None)/10))
        scale = "\u00a0▁▂▃▄▅▆▇█"
        lines = [f" 实测面积  {first:.2f} → {last:.2f} m²"]
        for i in (2,1,0):
            label = str(ceiling) if i == 2 else ("0" if not i else "")
            bars = "".join("┊" if v is None else scale[min(8,max(0,round(24*v/ceiling)-8*i))]
                           for v in bins)
            lines.append(f"{label:>5}│{bars}")
        left, right = f"{t0/1e9:.1f} s", f"{t1/1e9:.1f} s"
        if len(bins) >= len(left)+len(right)+1:
            lines.append(" "*6 + left + " "*(len(bins)-len(left)-len(right)) + right)
        else:
            lines.append(f"      {left} → {right}")
        return "\n".join(lines).replace(" ", "\u00a0")


def refusal(row):
    code = row["status"]
    text = REASON.get(code, code.replace("_", " "))
    why = row.get("why") or row.get("terminal_reason")
    if isinstance(why, (tuple, list)) and why and why[0] in REASON:
        detail = REASON[why[0]]
        if detail not in text and code != "goal_hard_obstacle":
            return f"{text} · {detail}"
    reasons = Counter(t[1] for t in row.get("prefix_trials", []) if len(t) > 1)
    if reasons:
        cause, count = reasons.most_common(1)[0]
        if cause in REASON:
            text += f" · {REASON[cause]} ×{count}"
    return text


def measured_change(previous, row, replay):
    """Measure movement between consecutive observations. No command or ACK inference."""
    if not previous or not row.get("measured_pose") or not previous.get("measured_pose"):
        return None
    if row["version"] != previous["version"] + 1:
        return None
    elapsed = row["stamp_ns"] - previous["stamp_ns"]
    if elapsed <= 0 or (not replay and elapsed != 100_000_000):
        return None
    x, y, a = previous["measured_pose"][:3]
    u, v, b = row["measured_pose"][:3]
    d, da = math.hypot(u-x, v-y), math.remainder(b-a, math.tau)
    if replay:
        return f"实录位移  {d:.3f} m"
    if d <= 1e-7:
        if abs(da) <= 1e-7:
            return "上步实测  静止"
        angle = abs(math.degrees(da))
        value = f"{angle:.2f}°" if angle >= .005 else f"{abs(da):.3g} rad"
        return f"上步实测  {'左转' if da > 0 else '右转'} {value}"
    along = (u-x) * math.cos(a) + (v-y) * math.sin(a)
    kind = "位移" if abs(abs(along)-d) > 1e-6 else ("前进" if along > 0 else "倒车")
    return f"上步实测  {kind} {d * 100:.2f} cm"


def target_text(row):
    goal = row.get("requested_goal") or row.get("target")
    if not goal:
        return ""
    pose = row.get("measured_pose")
    distance = row.get("remaining_goal_m")
    if distance is None and pose:
        distance = math.dist(pose[:2], goal[:2])
    label = "探索目标" if row.get("goal_type") else "终点"
    result = f"{label}  ({goal[0]:.2f}, {goal[1]:.2f})"
    if distance is not None:
        result += f"  ·  直距 {distance:.2f} m"
    return result


def plan_text(row):
    if row.get("at_final_goal"):
        return "终姿已确认  ·  Goal pose confirmed"
    if not row.get("ok"):
        return ("等待选择目标" if row["status"] == "waiting_goal" else "无路径  " + refusal(row))
    word = row.get("word", "")
    method = " + ".join(dict.fromkeys(METHODS.get(v, v) for v in row.get("connectors", [])))
    if row.get("revalidated"):
        method = "余段重验通过"
    if not word:
        return "计划  无剩余动作"
    first = ACTIONS.get(word[0], word[0])
    return f"计划首动作  {first}" + (f"  ·  {method}" if method else "")


class MissionDisplay:
    def __init__(self, replay=False, garage=False):
        self.replay = replay
        self.garage = garage
        self.previous = self.latest = self.first_stamp = None
        self.manual = False

    def lines(self, row):
        t = row["stamp_ns"]
        if not self.latest or t < self.latest["stamp_ns"] or row["version"] < self.latest["version"]:
            self.manual = False
            self.first_stamp, self.previous, self.latest = t, None, None
        if self.latest and t > self.latest["stamp_ns"]:
            self.previous = self.latest
        self.latest = row
        mode = ("回放 · 无控制" if self.replay else "车库仿真" if self.garage else
                "自主探索" if "goal_type" in row else "仿真导航")
        switch = row.get("handoff") or {}
        phase = switch.get("phase")
        mode = {"return_home": "任务返航", "manual": "人工导航", "cancelled": "目标已取消"}.get(phase, mode)
        elapsed = (t-self.first_stamp if self.replay else t) / 1e9
        if phase and switch.get("start_ns") is not None:
            elapsed = (t-switch["start_ns"])/1e9
        lines = [f"{mode}    v{row['version']}   ·   {elapsed:.1f} s"]
        if self.replay:
            sec, ns = divmod(row.get("map_ns", t), 10**9)
            stamp = f"{sec}.{ns:09d}"
            revision = row.get("replay_revision")
            if row.get("unmatched_input"):
                lines.append(f"输入戳 {stamp}  ·  未接入")
            elif revision is not None:
                label = f"重算 {revision}" if revision else "初算"
                lines.append(f"图戳 {stamp}  ·  {label}")
            else:
                lines.append(f"图戳 {stamp}")
        if phase == "exploration" and switch.get("start_ns") is not None and switch.get("return_after_ns"):
            remaining = switch["return_after_ns"] - (t-switch["start_ns"])
            lines.append(f"距计划返航  {max(0, remaining)/1e9:.1f} s")
        elif phase == "return_home":
            lines.append(f"返航始于 v{switch['switch_version']}   ·   目标为任务初姿")
        if phase and switch.get("home"):
            x, y, a = switch["home"]
            lines.append(f"紫菱形  初姿 ({x:.2f}, {y:.2f})  {math.degrees(a):.0f}°")
            if phase in ("manual", "cancelled") and switch.get("return_after_ns"):
                lines.append("人工接管  ·  自动返航已取消")
        area = row.get("measured_m2")
        if area is not None:
            last = self.previous.get("measured_m2") if self.previous else None
            delta = f"  ({area-last:+.2f})" if last is not None else ""
            unvisited = row.get("untraversed_m2")
            rest = f"   未驶 {unvisited:.2f} m²" if unvisited is not None else ""
            lines.append(f"实测 {area:.2f} m²{delta}{rest}")
            if "initial_measured_m2" in switch:
                lines.append(f"首帧实测 {switch['initial_measured_m2']:.2f}  ·  累计新增 {switch['gained_measured_m2']:.2f} m²")
                lines.append(f"仅靠先验 {switch['active_prior_only_cells']} 格  ·  路径用 {row['swept_prior_cells']} 格")
            elif not self.garage and not self.replay and row.get("prior_cells"):
                lines.append(f"路径仅靠先验  {row['swept_prior_cells']} 格  ·  方向门 {row.get('prior_gates', 0)} 项")
        if "sites" in row:
            link = f"枢纽 {row['sites']}   ·   核验边 {row['good_arcs']}" if "good_arcs" in row else f"枢纽 {row['sites']}"
            changes = row.get("changes") or {}
            if changes.get("withdrawn"):
                link += f"   ·   本帧撤销 {changes['withdrawn']} 条边"
            elif changes.get("rechecked"):
                link += f"   ·   复核 {changes['rechecked']} 条边"
            lines.append(link)
            if not self.garage and changes.get("withdrawn"):
                lines.append("粉红箭头为撤销边  ·  不可循迹")
        if target := target_text(row):
            if self.replay and (row.get("auto_selection") or {}).get("event") == "reselected":
                target = target.replace("终点", "新目标", 1)
            lines.append(("金箭头  " if phase else "") + target)
        if self.replay:
            selection = row.get("auto_selection") or {}
            change = selection.get("event")
            if change:
                self.manual = change == "manual"
            elif row.get("replay_revision", 0) > 0 and row.get("requested_goal"):
                self.manual = True
            if change in ("reselected", "released"):
                x, y = selection["old_goal"][:2]
                lines.append(f"旧目标  ({x:.2f}, {y:.2f})  ·  停车支撑丢失")
                lines.append("同帧改选  ·  已核准新路线" if change == "reselected" else "自动解锁  ·  等待可用目标")
            elif change == "locked":
                lines.append("自动选点  ·  锁定新目标")
            elif change == "held":
                lines.append("自动选点  ·  保留当前目标")
            elif change == "search":
                lines.append("自动选点  ·  等待可用目标")
            elif self.manual and row.get("requested_goal"):
                lines.append("人工目标  ·  自动选点已关闭")
            elif change == "cancelled" or row.get("status") == "input_rejected":
                self.manual = False
        if "goal_type" in row:
            lines.extend(exploration_lines(row))
        if row.get("ok") and not row.get("at_final_goal"):
            end = row.get("intermediate_target")
            length = f"{row['path_m']:.2f} m" if "path_m" in row else ""
            if row.get("intermediate") and end:
                purpose = PREFIX.get(row.get("prefix_source"), "观察")
                lines.append(f"仅{purpose}段  ({end[0]:.2f}, {end[1]:.2f})  ·  {length}")
            elif length:
                lines.append(f"规划长度  {length}   ·   {row['path_poses']} 个姿态")
        lines.append(plan_text(row))
        if self.replay:
            if row.get("status") == "input_rejected":
                lines.append("已清空规划图层  ·  保留历史实测")
            elif row.get("at_final_goal"):
                lines.append("实姿已与目标重合  ·  紫线为实录")
            elif row.get("ok"):
                lines.append("白线为未执行计划  ·  紫线为实录")
            else:
                lines.append("无核准路线  ·  紫线仅为实录")
        if phase and row.get("execution"):
            feedback = {"idle":"待回执", "tracking":"跟踪中", "stopped":"已停止", "reached":"段末到达",
                        "invalidated":"旧路已撤销", "failed":"失败", "rejected":"已拒绝", "fault":"执行故障"}
            lines.append("最近执行回执  " + feedback.get(row["execution"], row["execution"]))
        if not self.garage and row.get("measured_pose"):
            from scout_bringup.vehicle_display import clearance
            if not self.replay and row.get("swept_prior_cells") and row.get("prior_sweep_marked"):
                lines.append("浅紫点  ·  计划扫体仅靠先验的格")
            lines.append("橙红车头  ·  青箭头为上步位移方向")
            if not self.replay:
                state = "整车已出圈" if clearance(row["measured_pose"]) > 1.e-7 else "车体仍与先验区相交"
                lines.append("虚线圈  ·  起点 3 m  ·  " + state)
        motion = measured_change(self.previous, row, self.replay)
        if motion:
            lines.append(motion)
        elif not self.replay:
            lines.append("上步实测  等待连续位姿")
        if self.garage:
            lines.append("里程轨迹 XYZ   ·   规划投影 XY")
        return lines


def selected_leg(route):
    """Highlight only the first moving span of the supplied global waypoint polyline."""
    highlight = MarkerArray()
    def marker(ns, kind, width):
        item = Marker(header=route.header, ns=ns, id=0, type=kind, action=Marker.DELETE)
        item.pose.orientation.w = 1.
        item.scale.x = width
        item.color = ColorRGBA(r=1., g=.64, b=.14, a=1.)
        highlight.markers.append(item)
        return item
    halo = marker("next_waypoint", Marker.LINE_STRIP, .042)
    arrow = marker("route_bearing", Marker.LINE_STRIP, .046)
    for a, b in zip(route.poses, route.poses[1:]):
        p, q = a.pose.position, b.pose.position
        dx, dy = q.x-p.x, q.y-p.y
        size = math.hypot(dx, dy)
        if size < .001:
            continue
        halo.action = Marker.ADD
        halo.points = [Point(x=q.x+.155*math.cos(i*math.pi/20),
                             y=q.y+.155*math.sin(i*math.pi/20), z=q.z+.46) for i in range(41)]
        if size > .38:
            arrow.action = Marker.ADD
            x, y = p.x+.62*dx, p.y+.62*dy
            for u, v in ((-.15, .11), (0., 0.), (-.15, -.11)):
                arrow.points.append(Point(x=x+(u*dx-v*dy)/size, y=y+(u*dy+v*dx)/size, z=q.z+.46))
        break
    return highlight
