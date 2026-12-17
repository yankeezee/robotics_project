"""Verify the simulation traces and replay positions without the parent project archive."""
from pathlib import Path
import csv
import hashlib
import json
import math

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
OLD = ROOT / "pi-study/dec16/webots"


def records(name):
    with (HERE / name).open(encoding="utf-8-sig", newline="") as src:
        return list(csv.DictReader(src))


def check():
    if not __debug__:
        raise RuntimeError("Enable assertions for the audit")
    manifest = {r["name"]: r for r in records("manifest.csv")}
    rows = records("inventory.csv")
    assert len(manifest) == 10 and len(rows) == 17
    used = set()
    for r in rows:
        path = (ROOT / r["source"]).resolve()
        assert path.is_relative_to(ROOT / "output/mono/runs") and path.name == "trace.jsonl"
        raw = path.read_bytes()
        assert hashlib.sha256(raw).hexdigest() == r["sha256"]
        data = [json.loads(line) for line in raw.splitlines()]
        assert len(data) == int(r["n"])
        assert all(abs(q["t"] - i * .032) < 1e-8 for i, q in enumerate(data))
        points = [q["person"] for q in data]
        assert all(len(q) == 2 and all(math.isfinite(x) for x in q) for q in points)
        key = r["name"]
        if key in manifest:
            q = manifest[key]
            assert q["source_sha256"] == r["sha256"] and q["source"] == r["source"]
            replay = (HERE / (key + ".json")).read_bytes()
            assert hashlib.sha256(replay).hexdigest() == q["json_sha256"]
            assert len(points) == int(q["n"])
        elif key in ("cross511", "cross512", "oncoming511", "oncoming512"):
            replay = (OLD / (key + ".json")).read_bytes()
        else:
            continue
        assert json.loads(replay) == points, key
        used.add(key)
    assert len(used) == 14 and len(records("pairwise.csv")) == 85
    print("Verified 17 simulation sources and every sample in 14 pedestrian paths.")


if __name__ == "__main__":
    check()
