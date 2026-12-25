"""Create a relocatable Linux SDK archive from a built device tree."""
import argparse
import platform
import re
import subprocess
import tarfile
import tempfile
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("build", type=Path)
parser.add_argument("out", type=Path)
args = parser.parse_args()
source = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as temp:
    root = Path(temp) / "sdk"
    subprocess.run(["cmake", "--install", args.build, "--prefix", root], check=True)
    versions = list(root.glob("lib*/cmake/rocos_robot/rocos_robotConfigVersion.cmake"))
    if len(versions) != 1:
        raise SystemExit("Expected rocos_robot package. Build with ROCOS_BUILD_DEVICES=ON.")
    match = re.search(r'set\(PACKAGE_VERSION "([0-9.]+)"\)', versions[0].read_text())
    if not match:
        raise SystemExit("Missing package version")
    name = f"rocos_robot-{match[1]}-linux-{platform.machine()}"
    # The deployment machine must provide its own adapter identity.
    for profile in (root / "share/rocos_robot/devices").glob("*.yaml"):
        profile.write_text(re.sub(r"(?m)^( +usb_serial:).*$", r"\1 SET_LOCAL_SERIAL", profile.read_text()))
    (root / "INSTALL.txt").write_text((source / "sdk/INSTALL.txt").read_text())
    args.out.mkdir(parents=True, exist_ok=True)
    archive = args.out / (name + ".tar.gz")
    with tarfile.open(archive, "x:gz") as f:
        f.add(root, arcname=name)
    print(archive)
