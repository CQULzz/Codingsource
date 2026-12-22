"""Read-only evidence for opposed straight transits, independent of the planner.

The lane is in the gravity-aligned local map, centred on the starting x=0.
Only a narrow column of real HT data is retained. No world offsets, route,
or simulated terrain enter the encoder.
"""
import hashlib
import numpy as np

MASKS = ('me', 'ph', 'v', 'ob', 'hard', 'fresh', 'plane_valid', 'expired')
VALUES = ('h', 'slope_y', 's2', 's6')
RECORD = np.dtype([('stamp_ns', '<i8'), ('grid_sha256', 'u1', 32), ('centre_ij', '<i4', 2),
                   ('in_view', 'u1'), ('flags', 'u1', (19, 241)),
                   *((key, '<f4', 241) for key in VALUES)])


def encode(stamp, digest, grid, centre):
    """Rows are local x=-9..9, columns run from centre_y-120 to centre_y+120."""
    row = np.zeros(1, dtype=RECORD)[0]
    row['stamp_ns'] = stamp
    row['grid_sha256'] = np.frombuffer(bytes.fromhex(digest), dtype='u1')
    row['centre_ij'] = centre
    mid = 120+centre[0]
    row['in_view'] = 9 <= mid <= 231
    for key in VALUES:
        row[key] = grid[key][mid, ::-1] if row['in_view'] else np.nan
    if row['in_view']:
        for bit, key in enumerate(MASKS):
            flags = grid[key][mid-9:mid+10, :][::-1, ::-1]
            if not np.all((flags == 0.) | (flags == 1.)):
                raise ValueError('invalid lane mask ' + key)
            row['flags'] |= (flags.astype('u1') << bit)
    return row.tobytes()


def decode(raw, event):
    """Cross-bind a lane record to the exact subscriber event and GridMap hash."""
    if len(raw) != RECORD.itemsize or hashlib.sha256(raw).hexdigest() != event['lane_sha256']:
        raise ValueError('missing or altered strip')
    row = np.frombuffer(raw, dtype=RECORD)[0]
    if (row['stamp_ns'] != event['stamp_ns'] or row['grid_sha256'].tobytes().hex() != event['ht_sha256']
            or tuple(row['centre_ij']) != tuple(round(x/.04) for x in event['center'][:2])):
        raise ValueError('strip and GridMap metadata differ')
    return row
