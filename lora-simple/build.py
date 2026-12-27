"""Build each Ra-08 P2P image in a clean copy of the Ai-Thinker pingpong example (WSL)."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import secrets
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("sdk", type=Path, help="Ai-Thinker-LoRaWAN-Ra-08 SDK directory")
parser.add_argument("--new-pair", action="store_true", help="Replace existing pair and require reflashing both boards")
args = parser.parse_args()
sdk = args.sdk.resolve()
example = sdk / "projects/ASR6601CB-EVAL/examples/lora/pingpong"
if not (example / "Makefile").is_file():
    parser.error("Cannot find the pingpong example. Check the SDK path.")
if not args.new_pair and any((root / role / name).exists() for role in ("tx", "rx")
                             for name in (f"ra08_{role}.bin", "firmware-manifest.json")):
    parser.error("Existing firmware found. Back it up, then use --new-pair to replace both images.")

with tempfile.TemporaryDirectory(prefix="ra08-p2p-") as tmp:
    # Both images in one build belong to the same radio pair.
    key = secrets.token_bytes(16)
    pair_id = hashlib.sha256(key).hexdigest()[:12]
    for role in ("tx", "rx"):
        target = Path(tmp) / ("ra08_" + role)
        shutil.copytree(example, target, ignore=shutil.ignore_patterns("out"))
        shutil.copyfile(root / role / "pingpong.c", target / "src/pingpong.c")
        shutil.copyfile(root / "relay.h", target / "inc/relay.h")
        (target / "inc/pair_key.h").write_text(
            "static uint8_t pair_key[16] = {" + ", ".join(map(str, key)) + "};\n")
        subprocess.run(["make", "-j4"], cwd=target, check=True,
                       env=dict(os.environ, TREMO_SDK_PATH=str(sdk)))
        image = target / "out" / (target.name + ".bin")
        data = image.read_bytes()
        if not 8 < len(data) <= 128 * 1024 or (role == "tx" and b"transmitter ready" not in data) or (role == "rx" and b"receiver ready" not in data):
            raise ValueError(f"Wrong firmware output for {role}")
        manifest = {"board": "Ra-08-Kit", "chip": "ASR6601CB", "role": role,
                    "address": "0x08000000", "bytes": len(data), "pair": pair_id,
                    "sha256": hashlib.sha256(data).hexdigest()}
        if role == "rx":
            manifest["relay_active"] = "LOW"
        (target / "firmware-manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    for role in ("tx", "rx"):
        target = Path(tmp) / ("ra08_" + role)
        image = target / "out" / (target.name + ".bin")
        shutil.copyfile(image, root / role / image.name)
        shutil.copyfile(target / "firmware-manifest.json", root / role / "firmware-manifest.json")
    print(f"Built TX and RX for pair {pair_id}. Flash both boards. Keep the images private.")
