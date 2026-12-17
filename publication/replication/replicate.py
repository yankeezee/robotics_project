"""Create a new workspace from the frozen package and run offline checks only."""
from pathlib import Path, PurePosixPath
import argparse
import csv
import hashlib
import math
import shutil
import subprocess
import sys
import tempfile
import zipfile

HERE = Path(__file__).resolve().parent
TASKS = (
    "test_policy.py",
    "analysis.py --out primary-rebuilt",
    "verify.py",
    "contrast.py",
    "paired/paths/check_sources.py",
    "paired/schedules/build.py --check --sources --audit",
    "paired/diagnosis/diagnose.py",
    "paired/crossover/check.py",
    "paired/crossover/differences.py",
    "paired/audit.py",
    "paired/live_check.py",
    "paired/replay_choices.py",
    "paired/analyse.py",
)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def safe(parts):
    name = PurePosixPath(parts)
    if name.is_absolute() or ".." in name.parts or "\\" in parts or ":" in parts:
        raise ValueError(f"Unexpected member {parts!r}")
    return name


def verified_files():
    files = []
    for line in (HERE / "SHA256SUMS.txt").read_text(encoding="utf-8").splitlines():
        expected, name = line.split("  ", 1)
        src = HERE / safe(name)
        if src.is_symlink() or sha(src) != expected:
            raise ValueError(f"Unexpected file contents for {name}")
        files.append(src)
    if {p.name for p in files if p.suffix == ".zip"} != {"camera.zip", "positions.zip"}:
        raise ValueError("Both archives are required")
    print(f"Verified the SHA-256 digests of {len(files)} published files.", flush=True)
    return files


def unpack(files, out):
    if out.exists():
        raise FileExistsError("Choose a new, empty output path")
    out.mkdir(parents=True)
    count = 0
    for src in files:
        if src.suffix == ".zip":
            with zipfile.ZipFile(src) as z:
                for member in z.infolist():
                    dest = out / safe(member.filename)
                    if sys.platform == "win32" and len(str(dest)) > 257:
                        raise ValueError("Use a shorter, new destination with --out")
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    with z.open(member) as a, dest.open("xb") as b:
                        shutil.copyfileobj(a, b)
                    count += 1
        elif src.relative_to(HERE).parts[0] in ("pi-study", "output"):
            dest = out / src.relative_to(HERE)
            dest.parent.mkdir(parents=True, exist_ok=True)
            with src.open("rb") as a, dest.open("xb") as b:
                shutil.copyfileobj(a, b)
    print(f"Extracted {count} archive members into {out}", flush=True)


def compare_table(source, rebuilt):
    with source.open(encoding="utf-8-sig", newline="") as a, rebuilt.open(encoding="utf-8-sig", newline="") as b:
        for line, (x, y) in enumerate(zip(csv.reader(a), csv.reader(b), strict=True), 1):
            for u, v in zip(x, y, strict=True):
                if u == v:
                    continue
                try:
                    if math.isclose(float(u), float(v), abs_tol=1.e-8, rel_tol=1.e-8):
                        continue
                except ValueError:
                    pass
                raise ValueError(f"{source.name} at row {line}: expected {u!r}, received {v!r}")


def run(out):
    cwd = out / "pi-study/continuation"
    for command in TASKS:
        print(f"\n== {command} ==", flush=True)
        subprocess.run([sys.executable, "-B", *command.split()], cwd=cwd, check=True)
    source = HERE / "pi-study/continuation"
    tables = sorted(path.relative_to(source) for path in source.rglob("*.csv") if path.parent.name != "paths")
    for name in tables:
        compare_table(source / name, cwd / name)
    primary = cwd / "runs/main/analysis"
    rebuilt = sorted((cwd / "primary-rebuilt").glob("*.csv"))
    for p in rebuilt:
        compare_table(primary / p.name, p)
    if len(tables) != 23 or len(rebuilt) != 4:
        raise ValueError("Unexpected table count")
    print("All 27 regenerated CSV tables agree with the archived values.", flush=True)
    print(f"\nAll {len(TASKS)} checks completed. Detector outputs came from the archived logs.", flush=True)


def main():
    if not __debug__:
        raise RuntimeError("Run Python without optimization. These checks use assertions.")
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, help="Keep the expanded data and new tables in a new directory")
    p.add_argument("--verify-only", action="store_true", help="Verify package digests without extraction")
    p.add_argument("--unpack-only", action="store_true", help="Verify and extract without running checks")
    args = p.parse_args()
    if args.unpack_only and args.out is None:
        p.error("--unpack-only requires --out")
    files = verified_files()
    if args.verify_only:
        return
    if args.out:
        out = args.out.resolve()
        unpack(files, out)
        if not args.unpack_only:
            run(out)
    else:
        with tempfile.TemporaryDirectory(prefix="t19-") as tmp:
            out = Path(tmp) / "r"
            unpack(files, out)
            run(out)


if __name__ == "__main__":
    main()
