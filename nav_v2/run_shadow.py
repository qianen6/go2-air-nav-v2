"""Live Go2 read-only navigation preview. Outputs recommendations to stdout."""
import json
import time
import numpy as np
from .alignment import Align,local
from .decision import Navigator
from .sensors import main

class Preview:
    def __init__(self,args):
        if not np.isfinite([*args.goal,args.floor_z]).all():
            raise ValueError("goal and floor height must be finite")
        self.floor=args.floor_z
        self.align=Align()
        self.nav=Navigator(tuple(args.goal))
        self.last=None
    def __call__(self,event,_):
        t=event["t"]
        if event["kind"]=="tick":
            s=self.align.status(t)
            if s!="READY" and s!=self.last:
                self.nav.step((0.,0.),0.,np.empty((0,2)),t,ready=False)
                print(json.dumps(self.nav.stop(s)),flush=True)
                self.last=s
            return
        r=self.align.push(event)
        if r is None: return
        self.last=r["state"]
        if self.last!="READY":
            self.nav.step((0.,0.),0.,np.empty((0,2)),t,ready=False)
            print(json.dumps(self.nav.stop(self.last)),flush=True)
            return
        begin=time.perf_counter()
        pts=event["points"]
        z=pts[:,2]-self.floor
        p,a=self.align.start
        xy=local(pts[:,:2],p[:2],a)
        # Floor returns are positive evidence; gaps and occluded areas stay unknown.
        near=np.linalg.norm(xy-r["pose_xy"],axis=1)<=3.
        floor=(np.abs(z)<=.055)&near
        obstacle=(z>=.06)&(z<=.65)&near
        g=self.nav.grid
        cells=np.floor(xy/g.res).astype(int)
        occ=set(map(tuple,cells[obstacle]))
        # Floor beneath a previously seen obstacle alone is not proof of clearance.
        free={k for k in map(tuple,cells[floor]) if g.cells.get(k,(None,0))[0]!=2}
        g.observe(free,occ,t)
        local_points=local(xy[obstacle],r["pose_xy"],r["yaw"])
        out=self.nav.step(r["pose_xy"],r["yaw"],local_points,t)
        print(json.dumps(dict(t=t,compute_ms=(time.perf_counter()-begin)*1000,**out)),flush=True)

if __name__=="__main__":
    main(Preview)
