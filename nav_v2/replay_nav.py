"""Replay the same navigation preview used by the live, read-only entry point."""
import argparse
from .recording import read_events
from .run_shadow import Preview

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("recording")
    p.add_argument("--goal",type=float,nargs=2,default=(5.,0.))
    p.add_argument("--floor-z",type=float,required=True)
    a=p.parse_args()
    preview=Preview(a)
    for event in read_events(a.recording):
        preview(event,None)

if __name__=="__main__":
    main()
