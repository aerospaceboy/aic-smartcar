"""Scene-local motion feedback for initial departure and a subsequent green restart."""
from __future__ import annotations

from collections import deque
import math

from metacar import GearMode


class RollingStart:
    """Adapt the tested scene 23 breakaway controller to each departure from a junction stop."""
    def __init__(self):
        self.origin = None
        self.recent = deque(maxlen=3)
        self.breakaway = None
        self.pedal = 0.
        self.previous_a = 0.
        self.rising = False
        self.damping_until = -math.inf
        self.ready = False

    def step(self, st, car, dt):
        if car.gear != GearMode.DRIVE:
            self.origin = None
            return 0., 0.
        if self.origin is None:
            self.origin = (st.x,st.y,st.yaw,st.sim_t)
        x,y,yaw,t0 = self.origin
        elapsed = st.sim_t-t0
        if elapsed < .19:
            return 0., 0.
        dt = min(.055,dt)
        displacement = (st.x-x)*math.cos(yaw) + (st.y-y)*math.sin(yaw)
        self.recent.append((displacement,st.v))
        rolling = (len(self.recent)==3 and displacement-self.recent[0][0]>=.0025
                   and all(v>.005 for _,v in self.recent) and st.v>.025 and st.a>.36 and car.throttle>=.003)
        if self.breakaway is None and rolling:
            self.breakaway = st.sim_t
        if self.breakaway is None:
            ceiling = min(.012,.006+.0016*max(0.,elapsed-.45))
            self.pedal = min(ceiling,self.pedal+.048*dt)
            return self.pedal, 0.
        if st.sim_t-self.breakaway < .19:
            self.pedal = .0048
            return 0., .044 if st.v>.025 and st.a>.3 else 0.
        if st.a < .25:
            self.rising = False
        anticipated = st.a+2.6*max(0.,st.a-self.previous_a)
        self.previous_a = st.a
        if not self.rising and st.v<2.25 and (st.a>.65 or anticipated>2.8) and car.throttle>=.004:
            self.rising = True
            self.damping_until = st.sim_t+(.15 if st.v<1.3 else .13)
        if st.sim_t < self.damping_until and st.a>.25:
            self.pedal = min(self.pedal,.0065)
            scale = min(1.,max(0.,(st.v-.06)/.20))
            return 0., (.062 if st.v<1.3 else .046)*scale
        if st.a > 2.2:
            self.pedal = max(.002,self.pedal-dt*(.008 if st.a<3.1 else .029))
        else:
            self.pedal = min(.014,.0058+.0022*max(0.,st.v),self.pedal+dt*.012)
        self.ready = st.v>=2.55
        return self.pedal, 0.

