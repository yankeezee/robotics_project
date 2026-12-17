"""Strict source verification for the offline release. Preserve the frozen design hashes."""
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
MAP = json.loads((HERE / "source_map.json").read_bytes())
TRANSPORT = {"embedded.py", "edge/camera.py", "transfer/camera.py", "paired/series.py", "paired/live.py"}
if set(MAP["transport"]) != TRANSPORT:
    raise ValueError("Unexpected transport override list")


def source_matches(name, original_digest):
    relative = name.replace("\\", "/")
    path = (HERE / relative).resolve()
    if not path.is_relative_to(HERE):
        raise ValueError("Unexpected source path")
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if relative not in TRANSPORT:
        return digest == original_digest
    record = MAP["transport"][relative]
    return (original_digest == record["original_sha256"]
            and digest == record["published_sha256"])


def model_digest():
    """Compare identities only unless the reader independently supplies the detector."""
    expected = MAP["detector_sha256"]
    path = HERE.parents[1] / "output/mono/pi/native.onnx"
    if path.exists() and hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        raise ValueError("Provided detector does not match the recorded SHA-256")
    return expected
