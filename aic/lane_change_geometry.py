"""Build a smooth, checked connection between two published parallel lanes."""
import math

import numpy as np

from .geometry import RoutePath
from .parking_plan import VehicleFootprint,to_local


def quintic(value):
    t = np.clip(value,0,1)
    return t**3*(10+t*(-15+6*t))


def fit_lane_connector(st, goal, source, destination, body, obstacles, markings):
    _,_,_,origin = source
    _,_,width,target = destination
    _,_,orientation = origin.project(st.x,st.y)
    initial = np.array([st.x,st.y])
    terminal = np.array([goal.x,goal.y])
    forward = np.array([math.cos(orientation),math.sin(orientation)])
    along = float((terminal-initial)@forward)
    if along < 0:
        forward = -forward
        along = -along
    if along < 14:
        return None
    left = np.array([-forward[1],forward[0]])
    target_s,_,target_yaw = target.project(*initial)
    if abs(math.cos(target_yaw-orientation))<0.94:
        return None
    shift = float((np.asarray(target.point_at(target_s))-initial)@left)
    goal_lateral = float((terminal-initial)@left)
    if not 2.4 <= abs(shift) <= 5.2:
        return None
    # Reserve more room on the outside of the steering transition while
    # keeping the entire body inside the receiving lane after the change.
    inset = min(0.045*width,max(0.0,0.55-abs(goal_lateral-shift)))
    track_shift = shift-math.copysign(inset,shift)
    terminal_lateral = track_shift if abs(goal_lateral-track_shift)<=0.55+1e-8 else goal_lateral
    occupied = []
    for item in obstacles:
        if item.type.name in {"ROAD_MARK","PARKING_SLOT"} or math.hypot(item.pos_x-st.x,item.pos_y-st.y)>along+10:
            continue
        if (min(item.length,item.width)>0 and abs(item.vel_x)+abs(item.vel_y)<0.21):
            yaw = -math.radians(item.ori_z)
            occupied.append(VehicleFootprint(item.length,item.width).corners(item.pos_x,item.pos_y,yaw))
    station = np.linspace(0,along,max(3,math.ceil(along/.22)+1))
    radius = math.hypot(body.length,body.width)/2
    for length in (18.,16.,14.,12.):
        for delay in (0.,0.8,1.6):
            if delay+length+5.0 >= along:
                continue
            lateral = track_shift*quintic((station-delay)/length)
            lateral += (terminal_lateral-track_shift)*quintic((station-delay-length)/(along-delay-length))
            xy = initial + station[:,None]*forward + lateral[:,None]*left
            steps = np.gradient(xy,axis=0)
            heading = np.unwrap(np.arctan2(steps[:,1],steps[:,0]))
            curvature = np.max(np.abs(np.gradient(heading)/np.linalg.norm(steps,axis=1)))
            if curvature>0.18:
                continue
            margin = []
            for (x,y),yaw in zip(xy,heading):
                clear = math.inf
                for offset in (-0.10,0,0.10):
                    pose = x,y,yaw+offset
                    clear = min(clear,markings.at(*pose,body.length,body.width))
                    for obstacle in occupied:
                        if np.linalg.norm(np.mean(obstacle,axis=0)-(x,y))<10:
                            clear = min(clear,body.aabb_overlap(to_local(pose,obstacle)))
                margin.append(clear)
            samples = np.asarray(margin)
            between = np.linalg.norm(np.diff(xy,axis=0),axis=1)+radius*np.abs(np.diff(heading))
            lower = float(np.min(np.minimum(samples[1:],samples[:-1])-0.5*between))
            if lower>=0.38:
                return RoutePath(xy.tolist()),dict(transition_length_m=length,delay_m=delay,
                                                  continuous_margin_lower_m=lower,curvature_max=float(curvature),
                                                  endpoint_offset_from_goal_m=abs(terminal_lateral-goal_lateral))
    return None
