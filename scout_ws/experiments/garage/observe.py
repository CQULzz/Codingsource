#!/usr/bin/env python3
"""Read-only live audit. No scene files, simulator internals or publishers."""
import json
import math
import os
import time
import hashlib
import gzip
from pathlib import Path
from rclpy.serialization import serialize_message

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from scout_bringup.audit import Audit, event
from lane import encode


class GradeAudit(Audit):
    def __init__(self):
        super().__init__()
        self.seen = set()
        self.lane = (Path(self.file.name).with_name('lane.bin').open('xb')
                     if self.declare_parameter('direction_audit', False).value else None)

    def report(self, topic, msg):
        row = dict(received_ns=time.time_ns(), topic=topic, **event(msg))
        if topic == 'ht':
            raw = serialize_message(msg)
            row['ht_sha256'] = hashlib.sha256(raw).hexdigest()
            if (row['stamp_ns'] in (1700000000, 1800000000) or
                    (self.lane and row['stamp_ns'] in (14400000000, 14500000000, 14600000000))):
                # Offline witnesses around the original short/long run refusals.
                # Only the read-only recorder knows these timestamps.
                target = Path(self.file.name).parent / f"ht_{row['stamp_ns']}.cdr.gz"
                with gzip.open(target, 'xb', compresslevel=3) as f:
                    f.write(raw)
            a = {k: np.asarray(layer.data).reshape(241, 241).T
                 for k, layer in zip(msg.layers, msg.data, strict=True)}
            mask = a['me'] > .5
            if (msg.header.frame_id != 'map' or abs(msg.info.resolution-.04) > 1e-7
                    or np.any(mask & ((a['plane_valid'] < .5) | (a['ob'] > .5)))):
                raise ValueError('bad local plane transport')
            ix, iy = np.where(mask)
            cx, cy = (round(t/.04) for t in row['center'][:2])
            if self.lane:
                data = encode(row['stamp_ns'], row['ht_sha256'], a, (cx, cy))
                row['lane_sha256'] = hashlib.sha256(data).hexdigest()
                self.lane.write(data)
            if 16 <= row['stamp_ns']//100000000 <= 20:
                # Post-hoc window around the observed nav36_01 failure key.
                i, j = cx + 120 - (-1), cy + 120 - 97
                if 8 <= i <= 232 and 8 <= j <= 232:
                    keys = ('h','plane_valid','residual','slope_x','slope_y','hard','ob','me','v','s2')
                    patch = {k: a[k][i-8:i+9, j-8:j+9] for k in keys}
                    np.savez_compressed(Path(self.file.name).parent / f"cell_{row['stamp_ns']}.npz",
                                        **patch, stamp_ns=row['stamp_ns'], center_ij=(-1,97))
            self.seen.update(zip((cx+120-ix).tolist(), (cy+120-iy).tolist()))
            row['measured_union'] = len(self.seen)
            if len(ix):
                sx, sy = a['slope_x'][mask], a['slope_y'][mask]
                row['slope_median'] = [float(np.median(sx)), float(np.median(sy))]
                row['slope_deg_median'] = float(
                    np.median(np.degrees(np.arctan(np.hypot(sx, sy)))))
                row['uphill_rad'] = math.atan2(row['slope_median'][1], row['slope_median'][0])
                row['residual_p95_m'] = float(np.percentile(np.abs(a['residual'][mask]), 95))
        elif topic == 'odom':
            q = msg.pose.pose.orientation
            row['xyzw'] = [q.x, q.y, q.z, q.w]
        elif topic == 'path' and len(msg.poses) >= 2:
            p = msg.poses[1].pose.position
            row['next_xy'] = [p.x, p.y]
            q = msg.poses[1].pose.orientation
            row['next_yaw'] = math.atan2(2*(q.w*q.z+q.x*q.y), 1.-2*(q.y*q.y+q.z*q.z))
        self.file.write(json.dumps(row, allow_nan=False, separators=(',', ':'))+'\n')


def main():
    if (os.getenv('ROS_DOMAIN_ID') != '79' or os.getenv('ROS_LOCALHOST_ONLY') != '1'
            or os.getenv('ROS_DISCOVERY_SERVER')):
        raise SystemExit('Local domain 79 required')
    rclpy.init()
    node = GradeAudit()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.lane:
            node.lane.close()
        node.file.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
