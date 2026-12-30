"""Guard a local VIO epoch. A warning does not delete raw trajectory samples."""
from math import dist,isfinite
from collections import deque
class PoseGuard:
    def __init__(self):
        self.last=None
        self.bad=deque(maxlen=5)
        self.lost_at=None
    def update(self,t,p):
        if self.lost_at is not None:return False
        if not all(map(isfinite,(t,*p))):
            self.lost_at=t
            return False
        if self.last:
            prev,pt=self.last
            step=dist(p,pt)
            speed=step/max(.02,t-prev)
            self.bad.append(int(speed>4.5))
            if t<=prev or step>.85 or sum(self.bad)>=3:
                self.lost_at=t
        self.last=(t,tuple(p))
        return self.lost_at is None
