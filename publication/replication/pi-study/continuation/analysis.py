"""Paired 2 x 2 analysis. Reads one completed progress.jsonl and never runs a controller."""
import argparse
import csv
import hashlib
import json
import math
import random
from itertools import combinations, product
from pathlib import Path
from statistics import mean, median

if __package__:
    from . import scenarios
else:
    import scenarios

HERE = Path(__file__).resolve().parent
CELLS = tuple(product((False, True), repeat=2))
GROUPS = ("all", *scenarios.FAMILIES)
N_BOOT = 10_000
RANDOM_SEED = 261216
NUMERIC = ("end_s", "goal_error_m", "min_gap_m", "min_wall_m", "wait_s",
           "length_m", "init_x", "init_y", "init_yaw")
FLAGS = ("predictive", "memory", "clean", "goal", "overlap")
MASK_FLAGS = ("masked_sent", "masked_applied")


def require(ok, message):
    if not ok:
        raise ValueError(message)


def load_batch(path):
    data = path.read_bytes()
    expected = {c["seed"]: c for c in scenarios.cases()}
    require(len(expected) == 60, "expected exactly 60 case definitions")
    keys = set()
    blocks = {s: {} for s in expected}
    for n, line in enumerate(data.decode("utf-8-sig").splitlines(), 1):
        if not line.strip():
            continue
        r = json.loads(line)
        loc = f"line {n}: "
        require(isinstance(r, dict), loc + "not a record")
        seed, key = r.get("seed"), r.get("key")
        require(isinstance(key, str) and key and key not in keys, loc + "invalid or repeated key")
        require(type(seed) is int and seed in expected, loc + "unknown seed")
        case = expected[seed]
        require(r.get("scene") == case["scene"], loc + "wrong family")
        require(type(r.get("mask_step")) is int and r["mask_step"] == case["mask_step"],
                loc + "wrong scheduled omission")
        for field in FLAGS:
            require(type(r.get(field)) is bool, loc + f"{field} must be Boolean")
        for field in MASK_FLAGS:
            require(type(r.get(field)) in (int, bool) and r[field] in (0, 1),
                    loc + f"{field} must be 0 or 1")
        require(r["masked_applied"] <= r["masked_sent"], loc + "applied unsent sample")
        for field in NUMERIC:
            require(type(r.get(field)) in (int, float) and math.isfinite(r[field]),
                    loc + f"invalid {field}")
        t = r["end_s"]
        require(0 < t <= scenarios.DEADLINE + 1e-7, loc + "invalid end time")
        require(0 <= r["wait_s"] <= t + 1e-7 and r["length_m"] >= 0 and r["goal_error_m"] >= 0,
                loc + "invalid waiting, length or goal distance")
        person = r["min_gap_m"] <= 0
        wall = r["min_wall_m"] <= 0
        near = r["goal_error_m"] < .18
        require(r["clean"] == (near and not person and not wall), loc + "inconsistent clean result")
        require(r["overlap"] == person, loc + "inconsistent pedestrian overlap")
        require(r["goal"] == r["clean"], loc + "inconsistent goal")
        valid = {"person": person, "wall": wall, "goal": r["clean"],
                 "timeout": not (person or wall or near) and abs(t - scenarios.DEADLINE) <= 1e-7}
        require(valid.get(r.get("reason"), False), loc + "inconsistent termination")
        require(r["reason"] != "wall" or not person, loc + "pedestrian overlap has priority")
        policy = r["predictive"], r["memory"]
        require(policy not in blocks[seed], loc + f"duplicate policy {policy} at seed {seed}")
        keys.add(key)
        blocks[seed][policy] = r
    missing = [(s, p, m) for s, block in blocks.items() for p, m in CELLS if (p, m) not in block]
    require(not missing, f"{len(missing)} runs missing, first five: {missing[:5]}")
    return blocks, hashlib.sha256(data).hexdigest()


def describe_cell(scene, p, m, rows):
    clean = [r for r in rows if r["clean"]]
    x = dict(scene=scene, predictive=int(p), memory=int(m), n=len(rows), clean=len(clean),
             success_pct=100 * len(clean) / len(rows),
             person_overlap=sum(r["min_gap_m"] <= 0 for r in rows),
             wall_contact=sum(r["min_wall_m"] <= 0 for r in rows),
             timeout=sum(r["reason"] == "timeout" for r in rows),
             below_020m=sum(r["min_gap_m"] < .20 for r in rows),
             masked_sent=sum(r["masked_sent"] for r in rows),
             masked_applied=sum(r["masked_applied"] for r in rows))
    for k in ("min_gap_m", "min_wall_m", "wait_s"):
        vals = [r[k] for r in rows]
        x["median_" + k] = median(vals)
        x["mean_" + k] = mean(vals)
    for k in ("end_s", "length_m", "wait_s"):
        x["clean_median_" + k] = median(r[k] for r in clean) if clean else None
    return x


def compare(scene, blocks, factor, fixed):
    """Always subtract the off policy from the on policy."""
    off, on = ((False, fixed), (True, fixed)) if factor == "P" else ((fixed, False), (fixed, True))
    pairs = [(block[off], block[on]) for block in blocks]
    both = [(a, b) for a, b in pairs if a["clean"] and b["clean"]]
    x = dict(scene=scene, factor=factor, fixed_factor="M" if factor == "P" else "P",
             fixed_value=int(fixed), n=len(pairs), both_clean=len(both),
             on_only=sum(b["clean"] and not a["clean"] for a, b in pairs),
             off_only=sum(a["clean"] and not b["clean"] for a, b in pairs),
             neither=sum(not a["clean"] and not b["clean"] for a, b in pairs))
    x["delta_clean_pp"] = 100 * (x["on_only"] - x["off_only"]) / len(pairs)
    for k in ("min_gap_m", "min_wall_m"):
        x["median_delta_" + k] = median(b[k] - a[k] for a, b in pairs)
    for k in ("end_s", "length_m", "wait_s"):
        x["both_median_delta_" + k] = median(b[k] - a[k] for a, b in both) if both else None
    return x


def block_effect(seed, block):
    y = {k: int(v["clean"]) for k, v in block.items()}
    dp0, dp1 = (y[True, m] - y[False, m] for m in (False, True))
    dm0, dm1 = (y[p, True] - y[p, False] for p in (False, True))
    rows = list(block.values())
    spread = max(math.hypot(a["init_x"] - b["init_x"], a["init_y"] - b["init_y"])
                 for a, b in combinations(rows, 2))
    angle = max(abs(math.remainder(a["init_yaw"] - b["init_yaw"], math.tau))
                for a, b in combinations(rows, 2))
    return dict(seed=seed, scene=rows[0]["scene"], P0M0=y[False, False], P0M1=y[False, True],
                P1M0=y[True, False], P1M1=y[True, True], P_pp=50 * (dp0 + dp1),
                M_pp=50 * (dm0 + dm1), interaction_pp=100 * (dp1 - dp0),
                init_spread_m=spread, init_spread_rad=angle,
                masked_sent=sum(r["masked_sent"] for r in rows),
                masked_applied=sum(r["masked_applied"] for r in rows))


def bootstrap(rows):
    strata = [[r["P_pp"] for r in rows if r["scene"] == s] for s in scenarios.FAMILIES]
    require(all(len(s) == 20 for s in strata), "unbalanced families")
    rng = random.Random(RANDOM_SEED)
    values = sorted(sum(sum(rng.choices(a, k=len(a))) for a in strata) / len(rows)
                    for _ in range(N_BOOT))

    def percentile(p):
        h = (len(values) - 1) * p
        lo = math.floor(h)
        return values[lo] + (h - lo) * (values[lo + 1] - values[lo])

    return [percentile(.025), percentile(.975)]


def analyse(path):
    batch, digest = load_batch(path)
    rows = [block_effect(seed, block) for seed, block in sorted(batch.items())]
    cells, paired, effects = [], [], []
    for scene in GROUPS:
        subset = [r for r in rows if scene == "all" or r["scene"] == scene]
        blocks = [batch[r["seed"]] for r in subset]
        for p, m in CELLS:
            cells.append(describe_cell(scene, p, m, [block[p, m] for block in blocks]))
        for factor, fixed in product(("P", "M"), (False, True)):
            paired.append(compare(scene, blocks, factor, fixed))
        effect = dict(scene=scene, n_blocks=len(subset))
        for field in ("P_pp", "M_pp", "interaction_pp"):
            effect[field] = mean(r[field] for r in subset)
        effects.append(effect)
    ci = bootstrap(rows)
    summary = dict(runs=4 * len(rows), starts=len(rows), input_sha256=digest,
                   primary="Mean within-seed effect of predictive rollout on clean success, percentage points",
                   P_pp=effects[0]["P_pp"], bootstrap_95_pp=ci, interval_degenerate=ci[0] == ci[1],
                   bootstrap_samples=N_BOOT, bootstrap_seed=RANDOM_SEED,
                   max_initial_pose_spread_m=max(r["init_spread_m"] for r in rows),
                   max_initial_yaw_spread_rad=max(r["init_spread_rad"] for r in rows),
                   masked_sent=sum(r["masked_sent"] for r in rows),
                   masked_applied=sum(r["masked_applied"] for r in rows),
                   all_four_masked_applied=sum(r["masked_applied"] == 4 for r in rows),
                   cells=cells, paired=paired, effects=effects)
    return summary, rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", nargs="?", type=Path, default=HERE / "runs/main/progress.jsonl")
    parser.add_argument("--out", type=Path, help="Create a new directory for JSON and CSV tables")
    args = parser.parse_args()
    try:
        summary, rows = analyse(args.input)
        if args.out:
            args.out.mkdir(exist_ok=False, parents=True)
            for name in ("cells", "paired", "effects", "blocks"):
                data = rows if name == "blocks" else summary[name]
                with (args.out / (name + ".csv")).open("x", encoding="utf-8", newline="") as f:
                    writer = csv.DictWriter(f, fieldnames=list(data[0]))
                    writer.writeheader()
                    writer.writerows(data)
            (args.out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n",
                                                   encoding="utf-8")
    except (OSError, ValueError, TypeError) as exc:
        parser.error(str(exc))
    print(json.dumps({k: v for k, v in summary.items() if k not in ("cells", "paired")},
                     indent=2, allow_nan=False))
    print("family P M clean/n person wall timeout gap<0.20m masked_applied")
    for c in summary["cells"]:
        print(c["scene"], c["predictive"], c["memory"], f"{c['clean']}/{c['n']}",
              c["person_overlap"], c["wall_contact"], c["timeout"], c["below_020m"], c["masked_applied"])


if __name__ == "__main__":
    main()
