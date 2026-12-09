"""Capture GO2 telemetry only. Cloud login is interactive; no credential logging."""
import argparse
import asyncio
from collections import Counter
import getpass
import logging
import re
import time
import numpy as np
from .alignment import Align
from .recording import Recorder

async def record(args,key,observer=None):
    from unitree_webrtc_connect import RTC_TOPIC,UnitreeWebRTCConnection,WebRTCConnectionMethod
    conn=UnitreeWebRTCConnection(WebRTCConnectionMethod.LocalSTA,ip=args.ip,aes_128_key=key)
    clk=time.monotonic
    enabled=False
    with Recorder(args.output) as recorder:
        align=Align()
        counts=Counter()
        origin=clk()
        error=None

        def save(e):
            recorder.write(e)
            r=align.push(e)
            if observer is not None:
                observer(e,r)
            if r:
                counts[(e["kind"],r["state"])]+=1

        def callback(stream,msg):
            nonlocal error
            if error is not None:
                return
            t=clk()-origin
            try:
                d=msg["data"]
                if stream=="pose":
                    h,p=d["header"],d["pose"]
                    stamp=h["stamp"]
                    e=dict(frame=str(h["frame_id"]),source_time=[int(stamp["sec"]),int(stamp["nanosec"])],
                           xyz=[float(p["position"][a]) for a in "xyz"],
                           xyzw=[float(p["orientation"][a]) for a in "xyzw"])
                else:
                    e=dict(frame=str(d["frame_id"]),source_time=float(d["stamp"]),
                           voxel_origin=[float(v) for v in d["origin"]],resolution=float(d["resolution"]),
                           points=np.asarray(d["data"]["points"]).copy())
                ev=dict(kind=stream,t=t,**e)
                # JSON metadata cannot contain NaN; invalid XYZ arrays can be replayed and rejected.
                from json import dumps
                dumps({k:v for k,v in ev.items() if k!="points"},allow_nan=False)
            except (KeyError,ValueError,TypeError,OverflowError):
                ev=dict(kind="invalid",stream=stream,t=t)
            try:
                save(ev)
            except Exception as exc:
                error=exc
        try:
            await asyncio.wait_for(conn.connect(),20)
            ch=conn.datachannel
            ch.set_decoder("native")
            if not await asyncio.wait_for(ch.disableTrafficSaving(True),5):
                raise RuntimeError("Device declined point cloud streaming setup")
            ps=ch.pub_sub
            ps.subscribe(RTC_TOPIC["ROBOTODOM"],lambda m:callback("pose",m))
            ps.subscribe(RTC_TOPIC["ULIDAR_ARRAY"],lambda m:callback("cloud",m))
            ps.publish_without_callback(RTC_TOPIC["ULIDAR_SWITCH"],"on")
            enabled=True
            deadline=clk()+args.seconds
            while clk()<deadline:
                if error is not None: raise error
                save(dict(kind="tick",t=clk()-origin))
                await asyncio.sleep(.05)
        finally:
            try:
                if enabled:
                    ps.publish_without_callback(RTC_TOPIC["ULIDAR_SWITCH"],"off")
                    await asyncio.sleep(.25)
            finally:
                await conn.disconnect()
        if error is not None: raise error
        print(dict(recorder.counts))
        for (kind,state),count in sorted(counts.items()):
            print(kind,state,count)
        if not counts[("cloud","READY")]:
            raise RuntimeError("No usable cloud/pose pairs")

def main(observer_factory=None):
    from pathlib import Path
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output")
    p.add_argument("--ip",required=True)
    p.add_argument("--sn",required=True)
    p.add_argument("--seconds",type=int,default=30,choices=range(1,121),metavar="1..120")
    p.add_argument("--region",choices=("cn","global"),default="cn")
    if observer_factory is not None:
        p.add_argument("--goal",type=float,nargs=2,default=(5.,0.),metavar=("X","Y"))
        p.add_argument("--floor-z",type=float,required=True,help="Measured floor height in odom")
    args=p.parse_args()
    if Path(args.output).exists(): p.error("output already exists")
    from unitree_webrtc_connect import UnitreeCloud
    logging.disable(logging.CRITICAL)
    cloud=UnitreeCloud(region=args.region)
    try:
        cloud.login_email(input("Unitree email: ").strip(),getpass.getpass("Password: "))
        devices=[d for d in cloud.list_devices() if d.sn==args.sn]
    except Exception as exc:
        p.exit(1,f"Cloud login/device lookup failed: {type(exc).__name__}\n")
    if len(devices)!=1 or not re.fullmatch("[a-fA-F0-9]{32}",devices[0].key or ""):
        p.exit(1,"Selected device or key unavailable\n")
    try:
        observer=observer_factory(args) if observer_factory else None
        asyncio.run(record(args,devices[0].key,observer))
    except Exception as exc:
        p.exit(1,f"Capture failed: {type(exc).__name__}\n")

if __name__ == "__main__":
    main()
