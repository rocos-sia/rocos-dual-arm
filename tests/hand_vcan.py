"""Never change host links. Skip on kernels without private user/network namespaces or vcan."""
from pathlib import Path
import os
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]

if not shutil.which("unshare") or not Path("/usr/sbin/ip").is_file():
    sys.exit(77)
setup = r"""
set -eu
ip=/usr/sbin/ip
for name in vcan0 vcan1; do
    "$ip" link add dev "$name" type vcan || exit 77
    "$ip" link set "$name" up || exit 77
done
exec "$@"
"""
private = ["unshare", "--user", "--map-root-user", "--net"]
if subprocess.run([*private, "true"]).returncode:
    sys.exit(77)
os.environ["ROCOS_TEST_PARENT_NETNS"] = os.readlink("/proc/self/ns/net")
sys.exit(subprocess.run([
    *private, "sh", "-ec", setup, "private-vcan", sys.argv[1],
    ROOT / "config/devices/l20_left.yaml", ROOT / "config/devices/rh56e2_right.yaml",
]).returncode)
