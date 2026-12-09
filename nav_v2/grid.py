"""Evidence grid: absent evidence is unknown, not free."""
import math
import numpy as np

UNKNOWN, FREE, OCCUPIED = 0, 1, 2

class Grid:
    def __init__(self, resolution=.05, radius=.28, lifetime=120):
        self.res=resolution
        self.radius=radius
        self.lifetime=lifetime
        self.cells={}
        n=math.ceil(radius/resolution)
        self.offsets=[(x,y) for x in range(-n,n+1) for y in range(-n,n+1)
                      if math.hypot(x,y)*resolution<=radius]
    def cell(self,xy):
        return tuple(np.floor(np.asarray(xy)/self.res).astype(int))
    def xy(self,k):
        return tuple((i+.5)*self.res for i in k)
    def observe(self, free, occupied, now):
        for k in free: self.cells[k]=(FREE,now)
        for k in occupied: self.cells[k]=(OCCUPIED,now)
    def snapshot(self,now):
        self.cells={k:v for k,v in self.cells.items() if now-v[1]<=self.lifetime}
        free={k for k,(s,_) in self.cells.items() if s==FREE}
        occ=set(self.cells)-free
        # Entire footprint needs evidence, including near unknown boundaries.
        available={(x,y) for x,y in free if all((x+i,y+j) in free for i,j in self.offsets)}
        return available,occ,free
