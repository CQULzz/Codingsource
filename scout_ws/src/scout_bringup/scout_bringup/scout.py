"""One public entry point, with the four existing launch descriptions as the authority."""
from collections import defaultdict
from difflib import get_close_matches
import os

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import Action, LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, ResetLaunchConfigurations
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch.utilities import perform_substitutions

from .garage import garage
from .launch_system import replay, simulation


MODES = ("replay", "navigation", "exploration", "garage")
# These options are declared by the child simulator launches. In particular,
# do not forward sim_sync_nav or source: the parent owns the feedback contract.
_SIM = {
    "sim_archive": "Simulator assets (SCOUT_ARCHIVE, SCOUT_ASSETS or SCOUT_DATA_ROOT)",
    "sim_workspace": "Directory containing sim_arm64 (SCOUT_WORK)",
    "sim_speed": "Maximum simulation speed in m/s",
    "sim_turn_rate": "Maximum simulation yaw rate in rad/s",
}
_AEDE = {
    "sim_record_dir": "New simulator evidence directory",
    "sim_feedback_timeout": "Feedback timeout in seconds",
    "sim_max_path_age": "Maximum path age in seconds",
}
_GARAGE = {
    "sim_step_period": "Simulation step period in seconds",
    "spawn_xyz": "Garage spawn coordinates",
    "spawn_yaw": "Garage spawn yaw in radians",
    "max_pitch_deg": "Maximum pitch in degrees",
    "max_roll_deg": "Maximum roll in degrees",
    "max_support_error_m": "Maximum support error in metres",
    "record_frames": "Garage frame recording limit",
}
_LAUNCH = {"launch-prefix", "launch-prefix-filter"}


def _description(mode, *, check_only):
    if mode == "replay":
        return replay(check_only=check_only, check_files=True)
    if mode == "garage":
        return garage(check_only=check_only, check_files=True)
    if mode in ("navigation", "exploration"):
        return simulation(mode, check_only=check_only, check_files=True)
    raise ValueError(f"Unknown Scout mode {mode!r}. Choose one of {', '.join(MODES)}")


def _options(mode, description):
    """Map public options to their original declarations, without applying defaults."""
    options = {}
    for arg in description.get_launch_arguments():
        # Garage used 'mode' for its own navigation/exploration selector.
        name = "garage_mode" if mode == "garage" and arg.name == "mode" else arg.name
        options[name] = arg
    if mode != "replay":
        for name, help_text in {**_SIM, **(_GARAGE if mode == "garage" else _AEDE)}.items():
            options.setdefault(name, DeclareLaunchArgument(name, description=help_text))
    return options


def _help(name, options):
    # Humble lists only the first declaration for duplicate names. Combine
    # descriptions here so e.g. Garage and replay never advertise each other's defaults.
    details = defaultdict(list)
    for mode, arg in options.items():
        desc = arg.description if arg.description != "no description given" else ""
        if arg.default_value is not None:
            if mode == "replay" and any(isinstance(t, IfElseSubstitution) for t in arg.default_value):
                ctx = LaunchContext()
                cases = []
                for recording in ("september", "october"):
                    ctx.launch_configurations["recording"] = recording
                    cases.append(f"{recording} → {perform_substitutions(ctx, arg.default_value)}")
                value = ", ".join(cases)
            else:
                value = "".join(token.describe() for token in arg.default_value)
            desc = f"{desc} (default {value or 'empty'})".strip()
        details[desc].append(mode)
    text = " | ".join(f"[{', '.join(modes)}] {desc}" for desc, modes in details.items())
    return DeclareLaunchArgument(name, description=text)


class SelectTask(Action):
    """Expose conditional CLI help while executing only one scoped task."""

    def __init__(self):
        super().__init__()
        self._catalog = defaultdict(dict)
        for mode in MODES:
            for name, arg in _options(mode, _description(mode, check_only=True)).items():
                self._catalog[name][mode] = arg

    def describe_conditional_sub_entities(self):
        return [("Selected Scout mode", [_help(k, v) for k, v in self._catalog.items()])]

    def execute(self, context):
        mode = LaunchConfiguration("mode").perform(context)
        check_only = LaunchConfiguration("check_only").perform(context) == "true"
        description = _description(mode, check_only=check_only)
        options = _options(mode, description)
        values = context.launch_configurations
        # LaunchContext also contains parent/internal settings. Ignore unrelated
        # inherited settings, but diagnose CLI typos and known wrong-mode options.
        cli = {s.split(":=", 1)[0] for s in context.argv if ":=" in s}
        public = self._catalog.keys() | {"mode", "check_only"} | _LAUNCH
        # Humble argv also contains arguments of an enclosing launch. Only
        # diagnose likely typos or attempts to override owned child settings.
        reserved = {"source", "sim_sync_nav", "show_vehicle"}
        typos = {k for k in cli - public if k in reserved or get_close_matches(k, public, cutoff=.8)}
        unknown = ((values.keys() & self._catalog.keys()) - options.keys()) | typos
        if unknown:
            wrong = sorted(unknown)[0]
            match = get_close_matches(wrong, [*options, "mode", "check_only"], n=1)
            hint = f" Did you mean {match[0]}?" if match else ""
            raise ValueError(f"Argument {wrong!r} is unavailable in mode:={mode}.{hint} "
                             "Run ros2 launch scout_bringup scout.launch.py --show-args")
        selected = {arg.name: values[name] for name, arg in options.items() if name in values}
        selected.update({key: values[key] for key in _LAUNCH if key in values})
        if mode in ("navigation", "exploration"):
            try:
                get_package_prefix("scout_sim")
            except PackageNotFoundError as exc:
                raise RuntimeError("Build and source scout_sim for Indoor/Tunnel simulation. "
                                   "Use mode:=replay for a recording without a simulator.") from exc
        if mode != "replay":
            for key, variables in (
                ("sim_archive", ("SCOUT_ARCHIVE", "SCOUT_ASSETS", "SCOUT_DATA_ROOT")),
                ("sim_workspace", ("SCOUT_WORK",)),
            ):
                for variable in variables:
                    if os.environ.get(variable):
                        selected.setdefault(key, os.environ[variable])
                        break
        # Keep the caller's environment until local_domain/prepare validates it.
        # A fresh configuration prevents inactive defaults, including the outer
        # 'mode', from reaching nested perception and controller descriptions.
        return [GroupAction(actions=[ResetLaunchConfigurations(selected), description])]


def scout():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="replay", choices=MODES,
                              description="Run one task. Replay never starts a vehicle controller"),
        DeclareLaunchArgument("check_only", default_value="false", choices=["true", "false"],
                              description="Check launch settings, HT weights path, bag metadata or selected "
                                          "simulation package/plugin. Never start nodes or load the model"),
        SelectTask(),
    ])
