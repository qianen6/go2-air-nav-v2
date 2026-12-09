"""Deterministic limited-view simulator; truth is not passed to the planner."""
import argparse
import json
import math
import numpy as np
from .alignment import local
from .decision import Navigator
from .grid import Grid

SCENES={
 "empty":[],
 "box":[(1.55,2.,-.32,.32)],
 "left":[(1.55,2.,-.15,.55)],
 "right":[(1.55,2.,-.55,.15)],
 "three":[(1.1,1.5,-.45,.15),(2.45,2.85,-.12,.54),(3.65,4.05,-.48,.1)],
 "sealed":[(1.2,1.5,-2.1,2.1)],
 "occupied":[(5.0,5.4,-.42,.42)],
 "interrupted":[],
}
def run(scene,limit=90.):
    grid=Grid(resolution=.10,radius=.32)
    nav=Navigator(grid=grid)
    truth=np.array(list((i,j) for i in range(-10,67) for j in range(-20,20)))
    world=(truth+.5)*grid.res
    bad=np.zeros(len(truth),bool)
    for x,X,y,Y in SCENES[scene]:
        bad|=(world[:,0]>=x)&(world[:,0]<=X)&(world[:,1]>=y)&(world[:,1]<=Y)
    xy=np.zeros(2)
    yaw=0.
    angle=np.arange(360)*math.pi/180
    rays=np.column_stack((np.cos(angle),np.sin(angle)))[:,None,:]*np.arange(.05,3.05,.05)[None,:,None]
    obst={tuple(t) for t in truth[bad]}
    lookup=np.ones((77,40),bool)
    lookup[truth[:,0]+10,truth[:,1]+20]=bad
    result={}
    for i in range(round(limit/.2)+1):
        t=i*.2
        ready=not(scene=="interrupted" and t>=2)
        if ready and i%2==0:
            k=np.floor((rays+xy)/grid.res).astype(int)
            X,Y=k[:,:,0]+10,k[:,:,1]+20
            out=(X<0)|(Y<0)|(X>=77)|(Y>=40)
            hits=out|lookup[X.clip(0,76),Y.clip(0,39)]
            before=(hits.cumsum(axis=1)==0)
            first=hits&(hits.cumsum(axis=1)==1)&~out
            seen=set(map(tuple,k[first]))
            grid.observe(set(map(tuple,k[before])),seen,t)
        pts=np.array([grid.xy(k) for k in sorted(seen)]).reshape(-1,2)
        result=nav.step(xy,yaw,local(pts,xy,yaw),t,ready=ready)
        if result["state"] in {"ARRIVED","GOAL_OCCUPIED","WAIT_DATA","BLOCKED"}: break
        # Bounded ideal kinematics. All collision scoring uses separate truth.
        nextxy=xy+.2*result["vx"]*np.array([math.cos(yaw),math.sin(yaw)])
        if any(math.dist(nextxy,grid.xy(k))<.26 for k in obst):
            result["state"]="COLLISION"
            break
        xy=nextxy
        yaw+=.2*result["wz"]
    state=result["state"]
    if state not in {"ARRIVED","GOAL_OCCUPIED","WAIT_DATA","BLOCKED","COLLISION"}: state="TIMEOUT"
    return dict(scene=scene,state=state,time=round(t,2),error=round(math.dist(xy,nav.goal),3),xy=xy.round(3).tolist())

def main():
    p=argparse.ArgumentParser()
    p.add_argument("scene",choices=[*SCENES,"all"],default="all",nargs="?")
    a=p.parse_args()
    for scene in SCENES if a.scene=="all" else [a.scene]:
        print(json.dumps(run(scene)),flush=True)
if __name__=="__main__":
    main()
