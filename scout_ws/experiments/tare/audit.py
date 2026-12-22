"""Audit TARE source, ARM64 binaries and recorded fixed-input runs without starting ROS."""
import argparse
from collections import defaultdict
from hashlib import sha256
import json
from math import dist, isfinite
from pathlib import Path
import subprocess

UPSTREAM = Path("/mnt/data/lzz/Scout_project/home/lzz/tare_native_20261110")
WS = Path("/mnt/data/lzz/Orin/workspace")
STAGE = WS/"build/sim/tare_r1"
AEDE = WS/"indoor_arm64"
REV = "b6760adb4280b379567c76f4e684ce628e28ef71"
SCOPE = ("src", "include", "config")


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(path):
    return sha256(path.read_bytes()).hexdigest()


def git(*args):
    return subprocess.check_output(["git", "--no-optional-locks", "-C", UPSTREAM, *args])


def metadata(path):
    return json.loads(path.read_text())


def probe(path):
    info = subprocess.check_output(["file", "-L", path], text=True)
    require("ARM aarch64" in info, "not ARM64")
    linked = subprocess.check_output(["ldd", path], text=True)
    require("not found" not in linked, "unresolved dependency")
    deps = {}
    for line in linked.splitlines():
        if " => /" in line:
            name, full = line.strip().split(" => ", 1)
            if name.startswith(("libortools","libpcl_common","librclcpp.","libtf2.")):
                deps[name] = str(Path(full.split(" (0x",1)[0]).resolve())
    return dict(file=str(path), sha256=sha(path), architecture="aarch64", dependencies=deps)


def provenance():
    inputs, outputs = [metadata(STAGE/k) for k in ("inputs.json","outputs.json")]
    require(inputs["version"] == REV, "unexpected source version")
    upstream = git("ls-tree", "-r", "--name-only", REV+":src/tare_planner").decode().splitlines()
    files = [f for f in upstream if f.split("/")[0] in SCOPE]
    local_changes = []
    hashes = {}
    for f in files + ["package.xml", "CMakeLists.txt"]:
        blob = git("show", REV+":src/tare_planner/"+f)
        source = STAGE/"src"/f
        actual = source.read_bytes()
        if f == "CMakeLists.txt":
            require(actual.startswith(blob) and sha(source) == inputs["cmake"], "unexpected CMake changes")
        else:
            require(blob == actual, "staged source mismatch: "+f)
        require(sha256(blob).hexdigest() == inputs["files"][f]["sha256"], "bad input manifest")
        hashes[f] = sha(source)
        archive = UPSTREAM/"src/tare_planner"/f
        if archive.read_bytes() != blob:
            local_changes.append(f)
    bound = STAGE/"src/bound.cpp"
    extra = b'  node->declare_parameter<bool>("kUseFrontier", false);\n'
    require(bound.read_bytes().count(extra) == 1 and sha(bound) == inputs["declared"]
            and bound.read_bytes().replace(extra,b"") ==
            (STAGE/"src/src/tare_planner_node/tare_planner_node.cpp").read_bytes(), "unexpected variant")
    binaries = {}
    for name in ("tare_planner_node","tare_frontier_bound"):
        binary = STAGE/"build"/name
        require(sha(binary) == outputs[name], "historical output hash mismatch")
        binaries[name] = probe(binary)
    lib = Path(binaries["tare_planner_node"]["dependencies"]["libortools.so.9"])
    require(lib.name == "libortools.so.9.8.3296" and sha(lib) == inputs["lib"], "wrong OR-Tools")
    cfg = {}
    for pkg, node in (("terrain_analysis","terrainAnalysis"),("terrain_analysis_ext","terrainAnalysisExt")):
        binaries[node] = probe(AEDE/"install/native/lib"/pkg/node)
        for file in ("src/"+node+".cpp", "launch/"+pkg+".launch"):
            staged = AEDE/"src"/pkg/file
            original = UPSTREAM.parent/"cmu_sim_20261110/src"/pkg/file
            require(original.read_bytes() == staged.read_bytes(), "AEDE mismatch")
            cfg[pkg+"/"+file] = sha(staged)
            if file.startswith("launch/"):
                require(staged.read_bytes() == (AEDE/"install/native/share"/pkg/file).read_bytes(),
                        "launch configuration mismatch")
    return dict(upstream=git("remote","get-url","origin").decode().strip(), commit=REV,
                original_checkout=str(UPSTREAM), local_changes=local_changes,
                source_stage=str(STAGE/"src"), exact_src_include_config_files=len(files),
                staged_sha256=hashes, declared_main_sha256=sha(bound),
                cmake_suffix=(STAGE/"src/CMakeLists.txt").read_bytes()[len(blob):].decode(),
                executables=binaries, ortools=probe(lib), aede_source_sha256=cfg)


def audit(folder, proof):
    data = defaultdict(list)
    inputs, summary, exits, declared = [metadata(folder/name) for name in
         ("inputs.json","summary.json","exit.json","declared.json")]
    for line in (folder/"observations.jsonl").read_text().splitlines():
        row = json.loads(line)
        data[row["topic"]].append(row)
    n = summary["frame_count"]
    require(n > 0 and n%5 == 0 and len(data["input"]) == n, "scan count")
    require(inputs["domain"] == 81 and inputs["localhost"] and exits["native"] == 0, "protocol")
    variant = summary.get("variant","upstream")
    binary = {"upstream":"tare_planner_node","declared":"tare_frontier_bound"}[variant]
    for key,name in (("native",binary),("terrain","terrainAnalysis"),("extended","terrainAnalysisExt")):
        require(inputs["binaries"][key] == proof["executables"][name]["sha256"], "unexpected binary")
    require(inputs["config_sha256"] == proof["staged_sha256"]["config/indoor.yaml"], "wrong YAML")
    require(("kUseFrontier" in declared) == (variant == "declared"), "parameter mismatch")
    require(all(t["index"] == i and t["registered_points"] > 0 and
                t["bracket_ns"][0] <= t["stamp_ns"] <= t["bracket_ns"][1]
                for i,t in enumerate(data["input"],1)), "input order or registration")
    require(all(a["stamp_ns"] < b["stamp_ns"] for a,b in zip(data["input"],data["input"][1:])),
            "nonmonotone time")
    counts = {}
    for topic in ("terrain_map","terrain_map_ext"):
        counts[topic] = [e["points"] for e in data[topic]]
        require(len(counts[topic]) == n and min(counts[topic]) > 0
                and all(abs(a["stamp_ns"]-b["stamp_ns"]) <= 512 and
                        b["frame"] == "map" and a["index"] == b["prefix_frames"]
                        for a,b in zip(data["input"], data[topic])), "terrain mismatch")
    require(len(data["way_point"]) == 1+n//5 and data["way_point"][0]["prefix_frames"] == 0
            and abs(dist(data["way_point"][0]["xyz"], data["input"][0]["lidar_xyz"])-12.) < 1.e-5,
            "missing initialization-only waypoint")
    for topic in ("way_point","global_path","local_path","runtime","runtime_breakdown","exploration_finish"):
        rows = data[topic][1:] if topic == "way_point" else data[topic]
        require([e["prefix_frames"] for e in rows] == list(range(5,n+1,5)), "output order: "+topic)
    groups = []
    for i in range(n//5):
        way = data["way_point"][i+1]
        local = data["local_path"][i]["xyz"]
        glob = data["global_path"][i]["xyz"]
        require(all(isfinite(t) for xyz in local + glob + [way["xyz"]] for t in xyz), "nonfinite point")
        require(len(set(map(tuple,local))) > 1, "degenerate local path")
        groups.append(dict(scans=(i+1)*5, waypoint=way["xyz"], local_points=len(local),
                           local_unique_xyz=len(set(map(tuple,local))), global_points=len(glob),
                           global_unique_xyz=len(set(map(tuple,glob))),
                           runtime_ms=data["runtime_breakdown"][i]["ms"][-1],
                           finished=data["exploration_finish"][i]["data"]))
    return dict(label=folder.name, variant=variant, samples=n, groups=groups, exit_codes=exits,
                declared_frontier="kUseFrontier" in declared, parameters=summary.get("effective_bool_parameters"),
                same_input_hash=sha256(json.dumps(data["input"],sort_keys=True).encode()).hexdigest(),
                observation_sha256=sha(folder/"observations.jsonl"), terrain_point_counts=counts)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("runs", nargs="*",type=Path)
    arg = cli.parse_args()
    proof = provenance()
    records = [audit(p,proof) for p in arg.runs]
    if records:
        require(len({q["same_input_hash"] for q in records}) == 1, "different registered scan sequences")
        for q in records:
            q["counts_differ_from_first_at"] = {
              k:[i+1 for i,(a,b) in enumerate(zip(v,records[0]["terrain_point_counts"][k])) if a != b]
              for k,v in q["terrain_point_counts"].items()}
    print(json.dumps(dict(provenance=proof, runs=records), indent=2, allow_nan=False))
