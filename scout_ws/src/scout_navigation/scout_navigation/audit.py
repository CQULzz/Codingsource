"""Read a time-ordered list of real perception packets. No access to later observations."""
import argparse
import json
from math import atan2
from pathlib import Path

import numpy as np

from .engine import Engine


def load_packet(path):
    with np.load(path, allow_pickle=False) as arrays:
        if "root_m" in arrays:
            return {k: arrays[k] for k in ("ns", "xy", "ph", "v", "ob", "me", "h", "s", "hard", "fresh", "expired") if k in arrays}, arrays["root_m"]
        # Legacy R5/R6 archive. 'scores' is world [y,x,k], 'raw' is HT [k,-x,-y].
        raw = arrays["raw"]
        p = arrays["car"]
        root = [p[0, 3], p[1, 3], atan2(p[1, 0], p[0, 0])]
        packet = dict(ns=arrays["src_ns"], xy=(*arrays["centre"], .04),
                      ph=arrays["phys"], v=arrays["valid"], ob=arrays["occ"],
                      me=arrays["direct"] & arrays["phys"] & ~arrays["occ"],
                      h=arrays["ht_elevation"], s=raw)
        return packet, root


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="+", type=Path)
    parser.add_argument("--goal", default="auto", help="auto or x,y,yaw in metres and radians")
    parser.add_argument("--paths", action="store_true", help="include all verified poses and hub coordinates")
    parser.add_argument("--mode", default="navigation", choices=("navigation", "exploration"))
    parser.add_argument("--search-profile", default="baseline", choices=("baseline","repair"))
    args = parser.parse_args()
    e = Engine(args.goal, mode=args.mode, search_profile=args.search_profile)
    for f in args.files:
        packet, xyz = load_packet(f)
        e.ingest(packet, xyz)
        row = e.plan()
        if args.paths:
            row.update(path=e.path, waypoints=e.hubs, site_data=list(e.graph.sites.values()))
        print(json.dumps(dict(archive=f.parent.name + "/" + f.name, **row),
                         allow_nan=False, separators=(",", ":")), flush=True)


if __name__ == "__main__":
    main()
