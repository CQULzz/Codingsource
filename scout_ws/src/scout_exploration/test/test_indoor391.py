"""Input and accounting checks. No terminal proof is generated."""
from hashlib import sha256
import json
from pathlib import Path
import pytest

from indoor391_compare import SCOUT, ORDER, arm, describe, lines, PROTOCOL, N
from compare_closed_loop import archive, sha
from registered_install import COMMON, HOOK, NAV, ROOT, TOOLS, git, preflight, runtime
from tunnel_study import listing
from tunnel_compare import terminal
from tunnel_metrics import metrics

BASE=ROOT/"evidence/sim/path_ticks.AQnGQM55"/SCOUT
pytestmark=pytest.mark.skipif(not BASE.is_dir(),reason="requires original, unmodified historical evidence")


def test_old_scout_trial_records_motion_but_has_no_terminal_authorization():
    track=list(lines(BASE/"feedback/trajectory.jsonl"))
    nav=[r["source_status"] for r in track[1:]]
    assert len(track)==390 and len(nav)==389
    x=describe(track,nav,SCOUT)
    assert x["wait_to_permission_s"]==0 and len(x["first_five"])==5
    assert x["first_motion"]==x["first_translation"]==1 and x["no_permission_intervals"]==0
    assert metrics(track,nav,intervals=N-1)["integral_m2_s"] is None
    with pytest.raises(FileNotFoundError):
        terminal(BASE/"feedback",track,N)


def test_real_cpu_inputs_have_no_execution_receipts():
    folder=ROOT/"evidence/tare/sim_cpu82_01"
    x=list(lines(folder/"decisions.jsonl"))
    assert len(x)==82 and all(r["executed"] is False or r["executed"] is None for r in x)
    assert all(r["tare"]["state"]=="await_first" and not r["navigation"]["ok"] for r in x[:4])
    assert x[4]["tare"]["state"]=="new" and x[4]["tare"]["source_frame"]==5
    with pytest.raises(FileNotFoundError):
        terminal(folder,[],N)


STUDY = ROOT / "evidence/exploration/tunnel120_study"
MANIFEST = STUDY / "tare_indoor.json"
# Recorded before the trials in evidence/exploration/tunnel120/REGISTERED.md.
MANIFEST_SHA = "0b89bbbc1532b0d9ced5185b33db4f1c6016d172c2ce026adf5b05f55f934ae7"


def registered():
    assert sha(MANIFEST) == MANIFEST_SHA
    return json.loads(MANIFEST.read_bytes())


def test_391_reference():
    """Check the original input bytes and the instrumented build separately."""
    x = registered()
    assert (x["common"], x["navigation"], x["hook"]) == (COMMON, NAV, HOOK)
    assert x["protocol"] == PROTOCOL and list(ORDER) == ["tare", "pair_path_ticks"]
    assert len(x["tare"]["adapters"]) == 8 and x["tare"]["observations"] == 391
    expected = x["runtime"]
    assert len(expected) == 73
    assert sum(p.startswith("src/scout_navigation/scout_navigation/") for p in expected) == 18
    ref = git("ls-tree", "-r", "--name-only", COMMON, "--", "src").decode().splitlines()
    assert {p for p in ref if runtime(p)} | {HOOK} == set(expected)
    for name, digest in expected.items():
        if name != HOOK:
            assert sha256(git("show", COMMON + ":" + name)).hexdigest() == digest
        if name.startswith("src/scout_navigation/"):
            assert sha256(git("show", NAV + ":" + name)).hexdigest() == digest
    assert archive(STUDY) == x["checked"]["sources_manifest_sha256"]
    packed = {name: digest for digest, name in
              (line.split(None, 1) for line in (STUDY / "sources.sha256").read_text().splitlines())}
    for name, digest in {**expected, **x["overlays"]}.items():
        assert packed[name] == sha(STUDY / "build_frozen" / name) == digest
    location = ROOT / "evidence/sim/indoor391_01/tare39_01/location.json"
    bridge = Path(json.loads(location.read_bytes())["archive"]) / "bridge/experiments/tare"
    for name, digest in x["tare"]["adapters"].items():
        assert sha(bridge / name) == digest
    for name, digest in x["tare"]["assets"].items():
        assert sha(Path(name)) == digest


def test_391_preflight_never_signs_a_different_runtime():
    """The old registrar must still refuse source drift in the active tree."""
    x = registered()
    active = {name: sha(p) for p, name in listing(ROOT, TOOLS) if runtime(name)}
    if active != x["runtime"]:
        with pytest.raises(ValueError, match="different runtime module"):
            preflight()
    elif any(sha(ROOT / "experiments/tare" / p) != h for p, h in x["tare"]["adapters"].items()):
        with pytest.raises(ValueError, match="adapter or Indoor asset drift"):
            preflight()
    else:
        report = preflight()
        assert all(report[k] == x[k] for k in ("runtime", "protocol", "tare"))
