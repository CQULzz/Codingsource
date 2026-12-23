"""Arbitrate exploration, timed return and manual goals on matched simulator maps."""
from decimal import Decimal, InvalidOperation, ROUND_CEILING

from scout_navigation.lattice import S


RELAY_PROFILES = ("off", "rolling", "truncate", "arrival")


def deadline_ns(value):
    """Zero disables return. Round up to avoid an early switch."""
    try:
        seconds = Decimal(str(value))
    except InvalidOperation as exc:
        raise ValueError("invalid return_after_s") from exc
    if not seconds.is_finite() or not 0 <= seconds <= Decimal(2**63-1) / 10**9:
        raise ValueError("return_after_s must be finite, nonnegative and fit nanoseconds")
    return int((seconds * 10**9).to_integral_value(rounding=ROUND_CEILING))


def check_options(seconds, relay, *, exploration, policy, search, update, goal,
                  return_profile="progress", scene=""):
    delay = deadline_ns(seconds)
    if return_profile not in ("progress", "detour"):
        raise ValueError("unknown return_profile")
    if return_profile == "detour" and not (delay and exploration and scene in ("indoor", "tunnel")):
        raise ValueError("return_profile:=detour requires timed Indoor or Tunnel exploration")
    if relay not in RELAY_PROFILES:
        raise ValueError("unknown relay_profile")
    if not delay and relay == "off":
        return delay
    if not exploration or goal not in ("", "manual"):
        raise ValueError("return_after_s and relay_profile require simulated exploration without an initial goal")
    if relay != "off" and (policy, search, update) != ("rate_path_ticks", "baseline", "full"):
        raise ValueError("relay_profile requires rate_path_ticks, baseline search and full updates")
    return delay


class Handoff:
    """Bind one home pose to v1. Never issue another path from a goal callback."""
    def __init__(self, delay, return_profile="progress"):
        if return_profile not in ("progress", "detour") or (return_profile == "detour" and delay <= 0):
            raise ValueError("invalid return_profile or disabled timer")
        self.return_profile = return_profile
        self.delay = delay
        self.home = self.start = self.trigger = self.switch_version = None
        self.initial_cells = self.home_z = None
        self.phase = "exploration"
        self.pending = None
        self.error = None

    def request(self, engine, goal, error=None):
        engine.interrupt_exploration("input_rejected" if error else "manual_goal")
        # No further exploration or return may supersede a manual request.
        self.phase = "cancelled" if error else "manual"
        self.pending, self.error = goal, error
        # A new request, even at the old home pose, owns no return memory.
        engine.prefix_profile, engine.detours = "progress", None
        engine.manual_goal("")

    def on_map(self, engine, *, height=None):
        m = engine.mission
        if self.start is None:
            if m.version != 1:
                raise ValueError("missing initial exploration map")
            self.start = m.ns
            self.home = tuple(engine.measured[:3])
            self.home_z = height
            if hasattr(m, "measured_seen"):
                self.initial_cells = len(m.measured_seen)
        if self.pending is not None:
            goal, error = self.pending, self.error
            self.pending = self.error = None
            self.switch_version = m.version
            if error:
                raise ValueError(error)
            engine.manual_goal(goal)
        elif self.phase == "exploration" and self.delay and m.ns - self.start >= self.delay:
            engine.interrupt_exploration("return_home")
            engine.manual_goal(self.home)
            engine.prefix_profile, engine.detours = self.return_profile, None
            self.phase, self.trigger, self.switch_version = "return_home", m.ns, m.version

    def annotate(self, row, mission=None):
        if not self.delay and self.phase == "exploration":
            return
        row["handoff"] = dict(phase=self.phase, home=self.home, start_ns=self.start,
                              return_after_ns=self.delay, return_trigger_ns=self.trigger,
                              switch_version=self.switch_version)
        info = row["handoff"]
        if self.home_z is not None:
            info["home_z"] = self.home_z
        if mission is not None and self.initial_cells is not None and "measured_cells" in row:
            # Current direct support may expire. It is distinct from unique measured coverage.
            info.update(initial_measured_cells=self.initial_cells,
                        initial_measured_m2=round(self.initial_cells*S**2, 5),
                        gained_measured_m2=round((row["measured_cells"]-self.initial_cells)*S**2, 5),
                        active_prior_only_cells=len(mission.layer.support)-len(mission.direct))
