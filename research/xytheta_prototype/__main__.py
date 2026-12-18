"""Read one or more full, observed HT packets. No external services."""
import argparse
import json
import numpy as np
from . import Mission, Explorer, from_world


def run(files, task, goal, sim_prior, policy):
    mission = explorer = None
    for path in files:
        with np.load(path, allow_pickle=False) as p:
            root = from_world(*p["root_m"].tolist(), p["gear"].item())
            samples = p["readbacks"].tolist() if "readbacks" in p else ()
            if mission is None:
                mission = Mission(task, root, sim_prior=sim_prior)
            if p["task"].item() != task:
                raise ValueError("incorrect task in packet")
            version = mission.ingest_ht(p, task=task, parent=p["parent"].item(), root=root,
                                        readbacks=samples)
        if explorer is None:
            explorer = Explorer(mission)
        graph = explorer.graph
        decision = graph.plan(goal) if goal else explorer.decide(policy=policy)
        yield dict(kind="offline_observed_frame", frame=mission.history[-1],
                   version=version, graph=graph.summary(), decision=decision,
                   prior_edge_review=graph.feedback)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="+", help="observed frames in chronological order")
    parser.add_argument("--task", required=True)
    parser.add_argument("--goal", nargs=3, type=int, metavar=("IX", "IY", "HEAD"))
    parser.add_argument("--sim-prior", action="store_true")
    parser.add_argument("--policy", choices=("pair", "rate", "gain"), default="pair")
    args = parser.parse_args()
    for item in run(**vars(args)):
        print(json.dumps(item, allow_nan=False, separators=(",", ":")))


if __name__ == "__main__":
    main()
