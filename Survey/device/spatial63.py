"""Small, conservative ledger of image defects in one continuous VIO frame.

xy is a *viewing cue*, never a dimension. Angles are radians in the XY plane,
positive left. Image u increases to camera right. Use a new ledger on VIO reset.
No camera, network, storage or optional dependencies.
"""
from math import atan2, cos, hypot, isfinite, sin

LIMIT = 32
HISTORY = 8
KINDS = ('door', 'window', 'corner', 'glass', 'wall')
EDGES = ('left', 'right', 'top', 'bottom', 'none', 'multiple')
ISSUES = ('cut', 'blocked', 'glare', 'partial', 'clear', 'blur')


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and isfinite(v)


def _delta(a, b):
    return abs(atan2(sin(a-b), cos(a-b)))


def _ray(kind, issue, edge, pose, box):
    """Return bearing for the UI, then independently gate the metric ray."""
    if not isinstance(pose, dict) or not _num(pose.get('yaw')):
        return None, None
    yaw = atan2(sin(pose['yaw']), cos(pose['yaw']))
    if not (isinstance(box, (tuple, list)) and len(box) == 4 and
            all(_num(z) and 0 <= z <= 1000 for z in box)):
        return yaw, None
    l, top, r, bot = (z / 1000 for z in box)
    x, y, f, c = (pose.get(k) for k in ('x', 'y', 'fx', 'cx'))
    if not (_num(f) and .12 < f < 5 and _num(c) and .1 < c < .9
            and r-l > .025 and bot-top > .04):
        return yaw, None
    offset = atan2((l+r)/2-c, f)
    theta = atan2(sin(yaw-offset), cos(yaw-offset))
    if (not _num(x) or not _num(y) or kind == 'glass' or issue in ('blocked','glare','blur')
            or l < .018 or r > .982 or r-l > .80 or abs(offset) > 1.0
            or (issue == 'cut' and edge not in ('top','bottom'))
            or (issue == 'partial' and edge in ('left','right','multiple'))
            or (issue == 'clear' and (edge != 'none' or top < .018 or bot > .982))):
        return theta, None
    # Only a near-centre, in-box return gives weak corroboration. A window may
    # pass the beam to another surface. Never infer window depth from L1 alone.
    hit = pose.get('hit')
    depth = None
    if (isinstance(hit, (list, tuple)) and len(hit) == 2 and all(map(_num, hit))
            and top+.012 < .5 < bot-.012):
        dx, dy = hit[0]-x, hit[1]-y
        bearing = atan2(dy, dx)
        angle = atan2(sin(yaw-bearing), cos(yaw-bearing))
        u = c + f*sin(angle)/max(.01,cos(angle))
        if abs(angle) < .15 and l+.01 < u < r-.01 and _delta(theta,bearing) < .065:
            d = hypot(dx, dy)
            if not .8 <= d <= 10.:
                return theta, None
            if kind != 'window':
                depth = d
    return theta, (x, y, theta, (r-l)*cos(offset)/f, depth)


def _cross(a,b):
    """Forward intersection only, at least 35 cm baseline and ~7° parallax."""
    x, y, r = a[:3]
    dx, dy, s = b[0]-x, b[1]-y, b[2]
    if hypot(dx,dy) < .35 or not .12 <= _delta(r,s) <= 1.25:
        return None
    along = (dx*sin(s)-dy*cos(s))/sin(s-r)
    if not .8 <= along <= 10. or not .8 <= along*cos(s-r)-dx*cos(s)-dy*sin(s) <= 10.:
        return None
    return x + along*cos(r), y + along*sin(r)


def _fit(rows):
    # With a short bounded history, choose the best conditioned pair and
    # require agreement from *all* remaining views, including weak depths.
    choice = None
    angle = -1.
    for i, a in enumerate(rows):
        for b in rows[:i]:
            sep = _delta(a[2],b[2])
            if sep > angle:
                p = _cross(a,b)
                if p is not None:
                    choice, angle = p, sep
    if choice is None:
        return None
    widths = []
    for x,y,r,w,d in rows:
        dx,dy = choice[0]-x, choice[1]-y
        dist = hypot(dx,dy)
        if not .8 <= dist <= 10. or _delta(atan2(dy,dx),r) > .042:
            return None
        if d is not None and abs(dist-d) > .13 + .045*dist:
            return None
        widths.append(w*dist)
    return choice if max(widths) <= 1.48*min(widths) else None


def _can_close(rows):
    """The first row is the defect, the last must be a new view of it."""
    first,last = rows[0],rows[-1]
    if _cross(first,last) is None:
        return False
    if first[4] is not None and last[4] is not None:
        return True
    return any(all(hypot(other[0]-p[0],other[1]-p[1]) > .2 and
                   _delta(other[2],p[2]) > .064 for p in (first,last))
               for other in rows[1:-1])


class Spatial:
    """Input observations are single targets in acquisition order, seconds."""
    def __init__(self):
        self._tracks = []
        self._next = 1
        self._last = -float('inf')

    @staticmethod
    def _public(track):
        out={k:list(v) if isinstance(v,(list,tuple)) else v
             for k,v in track.items() if not k.startswith('_')}
        out['rays']=len(track['_rays'])
        out['ranges']=sum(row[4] is not None for row in track['_rays'])
        return out

    def items(self):
        return [self._public(q) for q in self._tracks]

    def observe(self, seq, t, kind, issue, edge, conf, pose, bbox):
        if (type(seq) is not int or seq < 0 or not _num(t) or t < self._last or not _num(conf)
                or not .68 <= conf <= 1 or kind not in KINDS
                or issue not in ISSUES or edge not in EDGES):
            return None
        if any(seq in q['seqs'] for q in self._tracks):
            return None
        self._last = t
        yaw, ray = _ray(kind,issue,edge,pose,bbox)
        defect = issue != 'clear'
        candidates = []
        if ray is not None:
            for q in self._tracks:
                if q['kind'] != kind or not q['_rays'] or q['status']=='closed':
                    continue
                rows = q['_rays']
                p = _fit(rows+[ray])
                if p is not None:
                    candidates.append((q,p))
        # Multiple compatible doors are not a correspondence. Do not use
        # nearest yaw or model confidence to break such a tie.
        if len(candidates) == 1:
            q,p = candidates[0]
            if defect and q['_anchor'] is None:
                q['_anchor'] = t
                q['edge'] = edge
                q['_rays'] = [ray]  # Never count earlier clear views as a rescan.
            else:
                q['_rays'] = q['_rays'][:1] + q['_rays'][1:][-(HISTORY-2):] + [ray]
            q['seqs'] = q['seqs'][:1]+q['seqs'][1:][-(HISTORY-2):]+[seq]
            q.update(xy=p, yaw=yaw, source='triangulated', issue=issue)
            if defect and edge!='none':
                q['edge']=edge
            if q['_anchor'] is not None:
                q['status'] = 'open'
                if (not defect and conf >= .83 and t-q['_anchor'] >= .5 and
                        _can_close(q['_rays'])):
                    q.update(status='closed', edge='none')
            return self._public(q)
        # A first clear view, an unlocalized observation or an ambiguous
        # match remains visible for review, never as a completed rescan.
        if len(self._tracks) == LIMIT:
            victim = next((q for q in self._tracks
                           if q['status']=='review' and q['issue']=='clear'),None)
            if victim is None:
                return None
            self._tracks.remove(victim)
        if candidates:
            ray = None
        xy = None
        if ray is not None and ray[4] is not None:
            xy = (ray[0]+ray[4]*cos(yaw), ray[1]+ray[4]*sin(yaw))
        q = dict(id='T%02d'%self._next,kind=kind,issue=issue,edge=edge,
                 status='open' if defect and ray else 'review',
                 xy=xy,yaw=yaw,seqs=[seq],
                 source='laser_hint' if xy else 'bearing' if yaw is not None else 'none',
                 _rays=[ray] if ray else [], _anchor=t if defect else None)
        self._next += 1
        self._tracks.append(q)
        return self._public(q)
