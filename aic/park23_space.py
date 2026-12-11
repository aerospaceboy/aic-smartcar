"""Full-body, slot-relative approach and parking paths for the independent scene-23 trial."""
import math
from dataclasses import dataclass

import numpy as np

from .parking_plan import VehicleFootprint, wrap

AXLE_OFFSET = 1.45
ROAD_CLEARANCE = .15
OBJECT_CLEARANCE = .18
STEP = .055


class ParkingPathNotFound(ValueError):
    """The published slot is reachable in neither certified direction."""


def axle_pose(center):
    x,y,h=center
    return x-AXLE_OFFSET*math.cos(h),y-AXLE_OFFSET*math.sin(h),h


def integrate(pose, distance, curvature):
    x,y,h=pose
    end=h+distance*curvature
    if abs(curvature)<1e-9:
        return x+distance*math.cos(h),y+distance*math.sin(h),h
    return x+(math.sin(end)-math.sin(h))/curvature,y+(math.cos(h)-math.cos(end))/curvature,wrap(end)


@dataclass
class Leg:
    gear: int
    samples: np.ndarray  # rear x, y, geometric heading, curvature
    station: np.ndarray

    @classmethod
    def sampled(cls,gear,points):
        ds=np.hypot(np.diff(points[:,0]),np.diff(points[:,1]))
        return cls(gear,points,np.r_[0.,np.cumsum(ds)])

    @property
    def length(self):
        return float(self.station[-1])


def arc(pose,distance,k):
    d=np.linspace(0.,distance,1+max(1,math.ceil(abs(distance)/STEP)))
    x,y,h=pose
    angle=h+k*d
    if abs(k)<1.e-9:
        xx=x+np.cos(h)*d
        yy=y+np.sin(h)*d
    else:
        xx=x+(np.sin(angle)-math.sin(h))/k
        yy=y+(math.cos(h)-np.cos(angle))/k
    return np.column_stack((xx,yy,angle,np.full_like(d,k)))


def approach(start,end):
    """Forward quintic in the measured start frame; both boundary headings are respected."""
    x,y,h=start
    c,s=math.cos(h),math.sin(h)
    dx,dy=end[0]-x,end[1]-y
    length=c*dx+s*dy
    delta=-s*dx+c*dy
    angle=wrap(end[2]-h)
    if length<3. or abs(angle)>.75:
        return None
    n=1+math.ceil(1.5*(length+abs(delta))/STEP)
    u=np.linspace(0.,1.,n)
    b=length*math.tan(angle)
    a3,a4,a5=10*delta-4*b,-15*delta+7*b,6*delta-3*b
    lat=u**3*(a3+u*(a4+u*a5))
    v=u**2*(3*a3+u*(4*a4+5*a5*u))/length
    a=u*(6*a3+u*(12*a4+20*a5*u))/length**2
    curvature=a/(1.+v*v)**1.5
    if np.max(abs(curvature))>.245:
        return None
    return Leg.sampled(1,np.column_stack((x+c*length*u-s*lat,y+s*length*u+c*lat,h+np.arctan(v),curvature)))


class Space:
    def __init__(self, geometry, slot, start, footprint, objects):
        self.body=footprint
        self.slot=slot
        self.objects=objects
        lines=set()
        lo=np.minimum(start[:2],(slot.x,slot.y))-14.
        hi=np.maximum(start[:2],(slot.x,slot.y))+14.
        for road in geometry["roads"]:
            for lane in road["lanes"]:
                for border in lane["borders"]:
                    if border["kind"] not in ("SIDE_LINE","MIDDLE_LINE","SOLID_LINE","DOUBLE_SOLID_LINE"):
                        continue
                    for a,b in zip(border["xy"],border["xy"][1:]):
                        if (max(a[0],b[0])<lo[0] or min(a[0],b[0])>hi[0] or
                                max(a[1],b[1])<lo[1] or min(a[1],b[1])>hi[1] or a==b):
                            continue
                        lines.add(tuple(sorted((tuple(a[:2]),tuple(b[:2])))))
        if not lines:
            raise ValueError("no published hard road boundaries")
        self.lines=np.array(sorted(lines),dtype=float)

    def clearances(self,centers,objects=None):
        """Exact segment-to-oriented-box distance and a conservative vehicle separating-axis gap."""
        x,y,h=centers[:,:3].T
        c,s=np.cos(h),np.sin(h)
        hl,hw=self.body.length/2,self.body.width/2
        roadgap=np.full(len(x),np.inf)
        radius=math.hypot(hl,hw)+1.4
        for (ax,ay),(bx,by) in self.lines:
            ix=np.flatnonzero((x>=min(ax,bx)-radius)&(x<=max(ax,bx)+radius)&
                              (y>=min(ay,by)-radius)&(y<=max(ay,by)+radius))
            if not ix.size:
                continue
            co,si=c[ix],s[ix]
            X,Y=ax-x[ix],ay-y[ix]
            a,b=co*X+si*Y,-si*X+co*Y
            vx,vy=bx-ax,by-ay
            dx,dy=co*vx+si*vy,-si*vx+co*vy
            gap=np.minimum(np.hypot(np.maximum(abs(a)-hl,0),np.maximum(abs(b)-hw,0)),
                           np.hypot(np.maximum(abs(a+dx)-hl,0),np.maximum(abs(b+dy)-hw,0)))
            for u,v in ((hl,hw),(-hl,hw),(hl,-hw),(-hl,-hw)):
                t=np.clip(((u-a)*dx+(v-b)*dy)/(vx*vx+vy*vy),0.,1.)
                gap=np.minimum(gap,np.hypot(a+dx*t-u,b+dy*t-v))
            hit=((abs(a+dx/2)<=hl+abs(dx)/2)&(abs(b+dy/2)<=hw+abs(dy)/2)&
                 (abs(a*dy-b*dx)<=hl*abs(dy)+hw*abs(dx)))
            roadgap[ix]=np.minimum(roadgap[ix],np.where(hit,0.,gap))
        objgap=np.full(len(x),np.inf)
        for ox,oy,oh,length,width in self.objects if objects is None else objects:
            ux,uy=math.cos(oh),math.sin(oh)
            dx,dy=ox-x,oy-y
            ca,sa=np.abs(c*ux+s*uy),np.abs(-s*ux+c*uy)
            a,b=length/2,width/2
            sep=np.maximum.reduce((np.abs(dx*c+dy*s)-hl-a*ca-b*sa,
                          np.abs(-dx*s+dy*c)-hw-a*sa-b*ca,
                          np.abs(dx*ux+dy*uy)-a-hl*ca-hw*sa,
                          np.abs(-dx*uy+dy*ux)-b-hl*sa-hw*ca))
            objgap=np.minimum(objgap,sep)
        return roadgap,objgap

    def slot_gaps(self,centers):
        x,y,h=centers[:,:3].T
        l,w=self.body.length/2,self.body.width/2
        c,s=math.cos(self.slot.psi),math.sin(self.slot.psi)
        u=(x-self.slot.x)*c+(y-self.slot.y)*s
        v=-(x-self.slot.x)*s+(y-self.slot.y)*c
        a,b=abs(np.cos(h-self.slot.psi)),abs(np.sin(h-self.slot.psi))
        return np.minimum(self.slot.length/2-abs(u)-l*a-w*b,self.slot.width/2-abs(v)-l*b-w*a)

    def terminal(self):
        """Optimize the complete rectangle inside the slot, independent of a center-radius threshold."""
        slot=self.slot
        c,s=math.cos(slot.psi),math.sin(slot.psi)
        dx=(slot.length-self.body.length)/2
        dy=(slot.width-self.body.width)/2
        if min(dx,dy)<=.025:
            return None
        u,v,theta=np.meshgrid(np.linspace(-dx+.025,dx-.025,27),
                               np.linspace(-dy+.025,dy-.025,19),np.radians([-1.,-.5,0,.5,1.]))
        u,v,theta=u.ravel(),v.ravel(),theta.ravel()
        poses=np.column_stack((slot.x+c*u-s*v,slot.y+s*u+c*v,slot.psi+theta))
        road,neighbors=self.clearances(poses)
        inside=self.slot_gaps(poses)
        merit=np.minimum.reduce((road-ROAD_CLEARANCE,neighbors-OBJECT_CLEARANCE,inside-.025))
        i=np.argmax(merit)
        # Refine the remaining small three-dimensional feasible region.
        for scale in (1.,.16):
            du,dv,dh=np.meshgrid(np.linspace(-dx/13,dx/13,13)*scale,
                                  np.linspace(-dy/9,dy/9,13)*scale,np.radians(np.linspace(-.52,.52,7))*scale)
            u,v,theta=u[i]+du.ravel(),v[i]+dv.ravel(),theta[i]+dh.ravel()
            poses=np.column_stack((slot.x+c*u-s*v,slot.y+s*u+c*v,slot.psi+theta))
            road,neighbors=self.clearances(poses)
            inside=self.slot_gaps(poses)
            merit=np.minimum.reduce((road-ROAD_CLEARANCE,neighbors-OBJECT_CLEARANCE,inside-.025))
            i=np.argmax(merit)
        return (tuple(poses[i]),float(inside[i]),float(road[i]),float(neighbors[i])) if merit[i]>=0 else None

    def certificate(self,leg):
        a=leg.samples
        center=np.column_stack((a[:,0]+AXLE_OFFSET*np.cos(a[:,2]),a[:,1]+AXLE_OFFSET*np.sin(a[:,2]),a[:,2]))
        road,other=self.clearances(center)
        # Hausdorff displacement bounds distance everywhere between samples.
        corner=math.hypot(AXLE_OFFSET+self.body.length/2,self.body.width/2)
        movement=np.diff(leg.station)*(1+corner*np.maximum(abs(a[:-1,3]),abs(a[1:,3])))/2
        rg=np.minimum(road[:-1],road[1:])-movement
        og=np.minimum(other[:-1],other[1:])-movement
        # Tighten the displacement bound on the final straight beside the curb.
        straight=(abs(a[:-1,3])+abs(a[1:,3])<1e-8)&((rg<ROAD_CLEARANCE)|(og<OBJECT_CLEARANCE))
        if np.any(straight):
            # A nearest-endpoint Lipschitz bound is already adequate unless
            # both sides must fit near the curb. Subdivide these intervals.
            for k in np.flatnonzero(straight):
                gap0=road[k:k+2].min()
                gap1=other[k:k+2].min()
                if gap0<ROAD_CLEARANCE or gap1<OBJECT_CLEARANCE:
                    return None
            idx=np.flatnonzero(straight)
            delta=center[1:]-center[:-1]
            grid=np.linspace(0.,1.,9)
            fine=(center[idx,None,:]+grid[None,:,None]*delta[idx,None,:]).reshape(-1,3)
            r,o=self.clearances(fine)
            rg[idx]=r.reshape(-1,9).min(axis=1)-movement[idx]/8
            og[idx]=o.reshape(-1,9).min(axis=1)-movement[idx]/8
        low_r,low_o=float(rg.min()),float(og.min())
        return (low_r,low_o) if low_r>=ROAD_CLEARANCE and low_o>=OBJECT_CLEARANCE else None


def plan(space, start, *, lead_in=approach):
    terminal=space.terminal()
    if terminal is None:
        raise ValueError("no whole-body terminal with road and obstacle margins")
    target=terminal[0]
    rear=axle_pose(start)
    # Construct entries backwards from a variable terminal. The straight
    # insertion and radius determine the staging pose rather than fixing it.
    for gear in (-1,1):
        for turn in (0.,-.15,.15,-.30,.30):
            initial_yaw=wrap(start[2]+turn)
            for variant in (0.,math.pi):
                goal=(*target[:2],wrap(target[2]+variant))
                last=axle_pose(goal)
                angle=wrap(last[2]-initial_yaw)
                if abs(angle)<.12 or abs(angle)>2.3:
                    continue
                for insertion in (2.4,3.2,1.7,3.9,1.,4.5,.45):
                    join=integrate(last,-gear*insertion,0.)
                    for radius in (4.8,4.,5.7,6.5,7.5):
                        curvature=math.copysign(1./radius,angle*gear)
                        arc_len=abs(angle)*radius
                        stage=integrate(join,-gear*arc_len,curvature)
                        turn_samples=arc(stage,gear*arc_len,curvature)
                        straight=arc(join,gear*insertion,0.)
                        entry=Leg.sampled(gear,np.vstack((turn_samples[:-1],straight)))
                        proof=space.certificate(entry)
                        if proof is None:
                            continue
                        lead=lead_in(rear,stage)
                        if lead is None:
                            continue
                        lead_proof=space.certificate(lead)
                        if lead_proof:
                            return [lead,entry],dict(target=list(goal),terminal_slot_m=terminal[1],terminal_road_m=terminal[2],
                                terminal_neighbor_m=terminal[3],certificates=[lead_proof,proof],insertion_m=insertion,
                                radius_m=radius,reference_offset_m=AXLE_OFFSET,stage=list(stage))
    raise ParkingPathNotFound("no swept-safe approach and insertion in either direction")
