"""Independent closed-grid line intersection audit. No production traversal helpers."""
from math import atan2, ceil, cos, floor, hypot, pi, sin

S = .04
OFFSETS = ((12,0),(9,9),(0,12),(-9,9),(-12,0),(-9,-9),(0,-12),(9,-9))


def closed_centres(start, end):
    # Work directly in world grid coordinates; intersect the line with four
    # segments of each candidate cell boundary using line-equation signs.
    ax, ay = start[0]/S, start[1]/S
    bx, by = end[0]/S, end[1]/S
    tol = 1.e-9
    for i in range(ceil(min(ax,bx)-.5-tol), floor(max(ax,bx)+.5+tol)+1):
        for j in range(ceil(min(ay,by)-.5-tol), floor(max(ay,by)+.5+tol)+1):
            # Along x and y the two projections already overlap by construction.
            # The line normal is the only remaining separating axis.
            distance = abs((i-ax)*(by-ay)-(j-ay)*(bx-ax))
            radius = .5*(abs(bx-ax)+abs(by-ay))
            if distance <= radius+tol:
                yield i, j


def enumerate_readers(a, b, command):
    x, y, yaw = a
    dx, dy = b[0]-x, b[1]-y
    turn = atan2(sin(b[2]-yaw), cos(b[2]-yaw))
    if command in "FR":
        assert abs(turn) < 1.e-7 and hypot(dx, dy) > 1.e-10
        signed = dx*cos(yaw)+dy*sin(yaw)
        assert (signed>0) == (command=="F") and abs(dx*sin(yaw)-dy*cos(yaw)) < 1.e-7
        bins, threshold = [floor(yaw*4/pi+.5)%8], 50
    else:
        assert command in "+-" and hypot(dx,dy) <= 1.e-7
        assert (turn>0) == (command=="+")
        lo, hi = sorted((yaw, yaw+turn))
        bins = [k % 8 for k in range(floor(lo*4/pi+.5), floor(hi*4/pi+.5)+1)]
        threshold = 65
    return {(i+OFFSETS[k][0],j+OFFSETS[k][1],k,threshold)
            for i,j in closed_centres(a,b) for k in bins}
