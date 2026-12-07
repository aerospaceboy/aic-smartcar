"""Reverse hybrid lattice search with a certified forward connector for a nose-first slot entry."""
import heapq
import itertools
import math
import numpy as np

from .park23_space import Leg, approach, axle_pose, integrate, arc, ROAD_CLEARANCE, OBJECT_CLEARANCE, AXLE_OFFSET
from .parking_plan import wrap


def nose_first(space, start):
    terminal=space.terminal()
    if not terminal:raise ValueError("no whole-body terminal")
    center,ins,rg,og=terminal
    # Front of the car points into the parking bay, away from the near traffic lane.
    h0=space.slot.psi
    dx,dy=start[0]-center[0],start[1]-center[1]
    side=math.cos(h0)*dx+math.sin(h0)*dy
    # Test both terminal heading senses, keeping forward arrival and a legal driving-lane approach.
    forward=wrap(h0+math.pi) if side<0 else h0
    goals=[(*center[:2],wrap(h0+math.pi)),(*center[:2],h0)]
    step=.72
    res=.20
    nhead=72
    cx,cy=center[:2]
    x0,y0=cx-13.,cy-14.
    nx,ny=131,141
    X,Y=np.meshgrid(x0+np.arange(nx)*res,y0+np.arange(ny)*res)
    flatx,flaty=X.ravel(),Y.ravel()
    allowed=np.empty((nhead,ny,nx),dtype=bool)
    for h in range(nhead):
        angle=h*2*math.pi/nhead
        points=np.column_stack((flatx+AXLE_OFFSET*math.cos(angle),flaty+AXLE_OFFSET*math.sin(angle),
                                np.full(flatx.shape,angle)))
        r,o=space.clearances(points)
        allowed[h]=((r>ROAD_CLEARANCE-.055)&(o>OBJECT_CLEARANCE-.055)).reshape(ny,nx)
    def cell(p):
        return (round((p[0]-x0)/res),round((p[1]-y0)/res),round(p[2]*nhead/(2*math.pi))%nhead)
    def admissible(p):
        i,j,h=cell(p)
        return 0<=i<nx and 0<=j<ny and allowed[h,j,i]
    def heuristic(p):
        return 4.05*max(0.,abs(wrap(p[2]-start[2]))-.30)
    he=[]
    nodes=[]
    costs={}
    serial=itertools.count()
    def push(p,cost,gear,parent,piece,goal):
        i,j,h=cell(p)
        key=(i,j,h,gear)
        if cost>=costs.get(key,1.e8):return
        costs[key]=cost
        index=len(nodes);nodes.append((p,cost,gear,parent,piece,goal))
        heapq.heappush(he,(cost+1.6*heuristic(p),next(serial),index))
    start_rear=axle_pose(start)
    for goal in goals:
        dest=axle_pose(goal)
        for d in (2.,3.,3.8,4.5):
            end=integrate(dest,-d,0.)
            part=Leg.sampled(1,arc(end,d,0.))
            if space.certificate(part):
                push(end,d,1,None,(end,1,d,0.),goal)
    rejected=set()
    while he and len(nodes)<145000:
        _,_,idx=heapq.heappop(he)
        p,cost,gear,parent,piece,goal=nodes[idx]
        if cost>34.:continue
        if abs(wrap(p[2]-start[2]))<.55 and idx not in rejected:
            lead=approach(start_rear,p)
            lp=space.certificate(lead) if lead else None
            if lp:
                pieces=[]
                at=idx
                while at is not None:
                    _,_,_,at,prim,_=nodes[at]
                    pieces.append(prim)
                legs=[lead];proofs=[lp]
                for g,batch in itertools.groupby(pieces,key=lambda el:el[1]):
                    batch=list(batch)
                    samples=[arc(o,g*d,k) for o,g,d,k in batch]
                    leg=Leg.sampled(g,np.vstack([a[:-1] for a in samples[:-1]]+[samples[-1]]))
                    proof=space.certificate(leg)
                    if not proof:break
                    legs.append(leg);proofs.append(proof)
                else:
                    return legs,dict(target=list(goal),terminal_slot_m=ins,terminal_road_m=rg,
                        terminal_neighbor_m=og,certificates=proofs,reference_offset_m=AXLE_OFFSET,
                        stage=list(p),nodes=len(nodes),layout="nose_first")
            rejected.add(idx)
        for g in (gear,-gear):
            for k in (-.245,.245,-.125,.125,0.):
                end=integrate(p,-g*step,k)
                if not admissible(end) or not admissible(integrate(p,-g*step/2,k)):continue
                surcharge=(2.3 if gear!=g else 0.)+abs(k-piece[3])*.35
                push(end,cost+step+surcharge,g,idx,(end,g,step,k),goal)
    raise ValueError(f"no fully certified nose-first connector in {len(nodes)} lattice states")
