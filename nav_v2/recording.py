"""Versioned JSONL index with lossless per-frame NumPy arrays."""
import json
from pathlib import Path
import numpy as np

class Recorder:
    def __init__(self, path):
        self.path = Path(path)
        self.path.mkdir(parents=True, exist_ok=False)
        self.index = (self.path / "events.jsonl").open("x", encoding="utf-8")
        self.frames = 0
        self.counts = {}

    def __enter__(self):
        return self

    def __exit__(self, kind, value, tb):
        self.index.close()
        (self.path / "manifest.json").write_text(json.dumps({
            "version": 1, "complete": kind is None, "counts": self.counts
        }, indent=2), encoding="utf-8")

    def write(self, event):
        e = dict(event)
        if e["kind"] == "cloud":
            file = f"cloud-{self.frames:06d}.npy"
            np.save(self.path / file, e.pop("points"), allow_pickle=False)
            e["file"] = file
            self.frames += 1
        self.index.write(json.dumps(e, allow_nan=False) + "\n")
        self.counts[e["kind"]] = self.counts.get(e["kind"], 0) + 1

def read_events(path):
    path = Path(path)
    with (path / "events.jsonl").open(encoding="utf-8") as f:
        for line in f:
            e = json.loads(line)
            if e["kind"] == "cloud":
                name = e.pop("file")
                if "/" in name or "\\" in name or not name.endswith(".npy"):
                    raise ValueError("invalid frame filename")
                e["points"] = np.load(path / name, allow_pickle=False)
            yield e
