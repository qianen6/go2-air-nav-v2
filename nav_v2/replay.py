"""Run an offline data-quality pass without importing the device SDK."""
import argparse
from collections import Counter
import json
import math
from .alignment import Align
from .recording import read_events

def replay(path):
    align, last = Align(), -math.inf
    for e in read_events(path):
        t = e["t"]
        if not math.isfinite(t) or t < last:
            raise ValueError("invalid receive-time order")
        last = t
        result = align.push(e)
        if result is not None:
            yield {"t":t,"event":e["kind"],**result}

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("recording")
    args = p.parse_args()
    counts = Counter((r["event"],r["state"]) for r in replay(args.recording))
    print(json.dumps({":".join(k):v for k,v in sorted(counts.items())},indent=2))

if __name__ == "__main__":
    main()
