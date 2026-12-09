"""Planner state, path lookahead and local recommendations; never commands hardware."""
import math
import numpy as np
from .grid import Grid
from .planner import line_ok,plan
from .alignment import local

def clearance(points,a,width=.25):
    p=local(points,[0,0],a)
    f=p[:,0]
    return float(f[(f>0)&(np.abs(p[:,1])<=width)].min(initial=3.))

class Navigator:
    def __init__(self,goal=(5.,0.),grid=None):
        self.goal=goal
        self.grid=grid or Grid()
        self.path=[]
        self.rejected=set()
        self.mode=None
        self.progress=None
        self.near_since=None
        self.arrived=False
    def stop(self,state):
        return dict(state=state,vx=0.,wz=0.)
    def step(self,xy,yaw,points,now,ready=True):
        if not ready:
            self.near_since=None
            self.path=[]
            return self.stop("WAIT_DATA")
        if self.arrived: return self.stop("ARRIVED")
        d=math.dist(xy,self.goal)
        if d<.15:
            if self.near_since is None or math.dist(xy,self.near_xy)>.05:
                self.near_since=now
                self.near_xy=tuple(xy)
            self.arrived=now-self.near_since>=1.
            return self.stop("ARRIVED" if self.arrived else "HOLD_GOAL")
        self.near_since=None
        start=self.grid.cell(xy)
        goal=self.grid.cell(self.goal)
        free,occ,observed=self.grid.snapshot(now)
        if goal in occ:
            self.path=[]
            return self.stop("GOAL_OCCUPIED")
        if self.path:
            while len(self.path)>1 and math.dist(xy,self.grid.xy(self.path[0]))<.25:
                self.path.pop(0)
            target=self.grid.xy(self.path[0])
            dist=math.dist(xy,target)
            if self.progress is None or self.progress[0]!=self.path[0] or dist<self.progress[1]-.08:
                self.progress=(self.path[0],dist,now)
            stalled=now-self.progress[2]>4.
            if self.mode=="EXPLORE" and ((len(self.path)==1 and dist<.16) or stalled):
                end=self.path[-1]
                r=round(.4/self.grid.res)
                self.rejected.update((end[0]+x,end[1]+y) for x in range(-r,r+1) for y in range(-r,r+1))
                self.path=[]
            elif stalled or not line_ok(start,self.path[0],free) or not all(
                line_ok(a,b,free) for a,b in zip(self.path,self.path[1:])):
                self.path=[]
        if not self.path:
            self.mode,path=plan(start,goal,free,occ,observed,self.rejected,round(.35/self.grid.res))
            self.path=path[1:]
            self.progress=None
            if not self.path:
                return self.stop(self.mode if not path else "HOLD_PATH")
        target=self.grid.xy(self.path[0])
        heading=math.atan2(target[1]-xy[1],target[0]-xy[0])
        err=lambda a: abs(math.atan2(math.sin(a-heading),math.cos(a-heading)))
        # Lab1: score forward directions by corridor clearance and target bearing.
        best=None
        for deg in range(-90,91,10):
            a=math.radians(deg)
            c=clearance(points,a)
            probe=max(.15,min(.55,math.dist(xy,target)))
            end=self.grid.cell((xy[0]+probe*math.cos(yaw+a),xy[1]+probe*math.sin(yaw+a)))
            if c>=min(1.,max(.58,math.dist(xy,target)+.2)) and line_ok(start,end,free):
                v=(err(yaw+a),abs(a),a,c)
                if best is None or v<best: best=v
        if best is None:
            self.path=[]
            return self.stop("REPLAN")
        _,_,a,c=best
        wz=max(-.8,min(.8,1.5*a))
        vx=.35*max(0.,min(1.,(c-.55)/.45)) if abs(a)<=math.radians(35) else 0.
        # Quantized candidates cannot represent targets behind the body.
        # Rotate in place only where the inflated map already certifies the footprint.
        shift=math.atan2(math.sin(heading-yaw),math.cos(heading-yaw))
        if abs(shift)>math.pi/2 and start in free:
            vx,wz=0.,math.copysign(.6,shift)
        return dict(state=self.mode,vx=min(vx,max(.09,.6*d)),wz=wz,target=target,
                    path=[self.grid.xy(k) for k in self.path],remaining=d,clearance=c)
