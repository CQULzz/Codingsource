"""Only measured poses, never path coordinates, drive these map-frame annotations."""
from collections import OrderedDict
from math import cos, sin, atan2, tau, hypot, isfinite
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

HALF_LENGTH = .465
HALF_WIDTH = .350
PRIOR_RADIUS = 3.
INK = (.035, .055, .10, 1.)
RIM = (.96, .98, 1., 1.)
NOSE = (1., .37, .14, 1.)
MOTION = (.1, 1., .9, 1.)


def clearance(pose):
    """Signed distance from the physical rectangle to the edge of the simulation prior."""
    x, y, heading = pose[:3]
    c, s = cos(heading), sin(heading)
    along = max(0., abs(c*x+s*y) - HALF_LENGTH)
    across = max(0., abs(c*y-s*x) - HALF_WIDTH)
    return hypot(along, across) - PRIOR_RADIUS


def marker(header, name, kind, width, colour):
    m = Marker(header=header, ns=name, id=0, type=kind, action=Marker.DELETE)
    m.pose.orientation.w = 1.
    m.scale.x = width
    m.color = ColorRGBA(r=colour[0], g=colour[1], b=colour[2], a=colour[3])
    return m


def stroke(header, name, coords, height, width, colour, dashed=False):
    m = marker(header, name, Marker.LINE_LIST if dashed else Marker.LINE_STRIP, width, colour)
    if coords:
        m.action = Marker.ADD
        m.points = [Point(x=float(x), y=float(y), z=float(height)) for x, y in coords]
    return m


def goal_marker(header, goal, z):
    """A Pose display cannot delete a latched goal when the lock is released."""
    arrow = marker(header, 'current_goal', Marker.ARROW, .075, (1., .83, .20, 1.))
    arrow.scale.y, arrow.scale.z = .18, .17
    if goal and all(isfinite(x) for x in goal[:3]):
        x, y, a = goal[:3]
        arrow.action = Marker.ADD
        arrow.points = [Point(x=float(x+d*cos(a)), y=float(y+d*sin(a)), z=float(z+.60)) for d in (0.,.60)]
    return MarkerArray(markers=[arrow])


def stamp(odom):
    return odom.header.stamp.sec * 10**9 + odom.header.stamp.nanosec


def measured(odom):
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    yaw = atan2(2.*(q.w*q.z+q.x*q.y), 1.-2.*(q.y*q.y+q.z*q.z))
    return p.x, p.y, yaw, p.z


def vehicle(odom, previous=None, *, replay):
    """Outline in world XY. The cyan chevron denotes direction only, with no length encoding."""
    h = odom.header
    x, y, yaw, z = measured(odom)
    c, s = cos(yaw), sin(yaw)
    def local(a, b):
        return x+a*c-b*s, y+a*s+b*c
    a, b = HALF_LENGTH, HALF_WIDTH
    body = [local(u,v) for u,v in ((a,b),(-a,b),(-a,-b),(a,-b),(a,b))]
    front = [local(.18,.205),local(a,0.),local(.18,-.205)]
    rim = [local(a,k) for k in (-.30,.30)]
    # A short hollow chevron behind the footprint points in the last measured direction.
    # Heading and travel can disagree. Never infer travel from the next planned action.
    motion = []
    if previous is not None and previous.header.frame_id == h.frame_id:
        dt = stamp(odom) - stamp(previous)
        u, v, _, _ = measured(previous)
        d = hypot(x-u,y-v)
        if d > 1.e-7 and ((replay and 0 < dt <= 200_000_000) or (not replay and dt == 100_000_000)):
            dx, dy = (x-u)/d, (y-v)/d
            motion = [(x-i*dx-j*dy, y-i*dy+j*dx) for i,j in ((.86,.125),(.66,0.),(.86,-.125))]
    circle = []
    if not replay:
        circle = [(PRIOR_RADIUS*cos(tau*i/144), PRIOR_RADIUS*sin(tau*i/144)) for i in range(144)]
    marks = [stroke(h,'simulation_prior',circle,z+.22,.031,(.92,.82,1.,.85),dashed=True)]
    for name, shape, height, width, colour in (
            ('hull',body,.87,.032,RIM), ('bow',rim,.92,.064,NOSE),
            ('heading',front,.97,.066,NOSE), ('last_translation',motion,1.02,.055,MOTION)):
        marks.append(stroke(h,name+'_edge',shape,z+height,width+.042,INK))
        marks.append(stroke(h,name,shape,z+height+.028,width,colour))
    return MarkerArray(markers=marks)


def home_markers(header, switch):
    """Outline the mission start pose, including the measured initial heading."""
    origin = switch.get("home")
    z = switch.get("home_z", 0.)
    ring, head = [], []
    if origin:
        x, y, a = origin
        c, s = cos(a), sin(a)
        def at(i, j):
            return x+i*c-j*s, y+i*s+j*c
        ring = [at(i,j) for i,j in ((.73,0.),(0.,.65),(-.73,0.),(0.,-.65),(.73,0.))]
        head = [at(i,j) for i,j in ((.68,-.14),(.88,0.),(.68,.14))]
    for name, coords in (("mission_home",ring),("initial_heading",head)):
        yield stroke(header, name+"_edge", coords, z+.42, .095, INK)
        yield stroke(header, name, coords, z+.46, .053, (.81,.52,1.,1.))


class VehicleView:
    """Join asynchronous odometry and decisions by stamp, including held-frame replans."""
    def __init__(self, replay):
        self.replay = replay
        self.samples = OrderedDict()
        self.current = self.previous = None

    def observe(self, odom):
        if odom.header.frame_id != 'map' or not all(map(isfinite, measured(odom))):
            return None
        t = stamp(odom)
        self.samples[t] = odom
        while len(self.samples) > 12:
            self.samples.popitem(last=False)
        if self.current and t == self.current['stamp_ns']:
            return self.render()
        return None

    def decide(self, state):
        old = self.current
        t = state['stamp_ns']
        if old and (t < old['stamp_ns'] or state['version'] < old['version']):
            self.previous = None
            self.samples = OrderedDict((s,o) for s,o in self.samples.items() if s == t)
        elif old and t > old['stamp_ns']:
            self.previous = old if state['version'] == old['version'] + 1 else None
        self.current = state
        return self.render()

    def render(self):
        from std_msgs.msg import Header
        t = self.current['stamp_ns']
        odom = self.samples.get(t)
        before = self.samples.get(self.previous['stamp_ns']) if self.previous else None
        if odom is None:
            # Clear stale geometry immediately. If odometry arrives later, observe() redraws it.
            header = Header(frame_id='map')
            header.stamp.sec, header.stamp.nanosec = divmod(t, 10**9)
            return MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)]), goal_marker(header,None,0.)
        goal = self.current.get('target')
        body = vehicle(odom, before, replay=self.replay)
        if not self.replay:
            body.markers.extend(home_markers(odom.header, self.current.get("handoff") or {}))
        return body, goal_marker(odom.header, goal, odom.pose.pose.position.z)
