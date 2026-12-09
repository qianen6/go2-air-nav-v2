"""Causal receive-time alignment. Source clocks are retained but not compared."""
from dataclasses import dataclass
import math
import numpy as np

@dataclass(frozen=True)
class Config:
    goal: tuple = (5.0, 0.0)
    resolution: float = .05
    min_height: float = .10
    max_height: float = .60
    pose_max_age: float = .2
    cloud_timeout: float = .5

def yaw(q):
    q = np.asarray(q, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError("invalid quaternion")
    n = np.linalg.norm(q)
    if not .95 <= n <= 1.05:
        raise ValueError("invalid quaternion norm")
    x,y,z,w = q / n
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))

def local(xy, origin, angle):
    c,s = math.cos(angle),math.sin(angle)
    return (np.asarray(xy)-origin) @ np.array([[c,-s],[s,c]])

class Align:
    def __init__(self, config=Config()):
        self.cfg = config
        self.pose = self.start = self.last_cloud = None

    def status(self, now):
        if self.last_cloud is None or now - self.last_cloud > self.cfg.cloud_timeout:
            return "WAIT_CLOUD"
        if self.pose is None or now - self.pose[0] > self.cfg.pose_max_age:
            return "WAIT_POSE"
        return "READY"

    def push(self, e):
        t, kind = e["t"], e["kind"]
        if kind == "tick":
            return {"state": self.status(t)}
        if kind == "invalid":
            if e["stream"] == "pose":
                self.pose = None
            else:
                self.last_cloud = None
            return {"state": "INVALID_" + e["stream"].upper()}
        if kind == "pose":
            try:
                if e["frame"] != "odom":
                    raise ValueError("unexpected pose frame")
                p = np.asarray(e["xyz"], float)
                if p.shape != (3,) or not np.isfinite(p).all():
                    raise ValueError("invalid position")
                self.pose = t,p,yaw(e["xyzw"])
            except ValueError:
                self.pose = None
                return {"state":"INVALID_POSE"}
            return None
        pts = e["points"]
        if (e["frame"] != "odom" or pts.ndim != 2 or pts.shape[1] != 3
                or not len(pts) or not np.isfinite(pts).all()):
            self.last_cloud = None
            return {"state":"INVALID_CLOUD"}
        self.last_cloud = t
        if self.status(t) != "READY":
            return {"state":"WAIT_POSE"}
        tp,p,a = self.pose
        if self.start is None:
            self.start = p,a
        start,b = self.start
        return {"state":"READY", "pose_age_s":t-tp, "point_count":len(pts),
                "pose_xy":local(p[:2],start[:2],b).tolist(),
                "yaw":math.atan2(math.sin(a-b), math.cos(a-b))}
