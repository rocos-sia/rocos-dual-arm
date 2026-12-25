"""Launch an isolated DDS session with a deliberately slow maintenance clock."""
from contextlib import ExitStack
from pathlib import Path
import subprocess as sp
import sys
import tempfile
import uuid

root = Path(__file__).resolve().parents[1]
coordinator, hand, probe = (Path(x).resolve() for x in sys.argv[1:])
group = ["177", "wake_" + uuid.uuid4().hex]
with tempfile.TemporaryDirectory() as tmp, ExitStack() as stack:
    cfg = Path(tmp) / "coordinator.yaml"
    text = (root / "config/coordinator.yaml").read_text()
    cfg.write_text(text.replace("tick_ms: 10", "tick_ms: 20")
                   .replace("devices/", str(root / "config/devices") + "/"))
    for command in ([hand, *group, root / "config/devices/l20_left.yaml", "--sim"],
                    [coordinator, *group, "--sim", cfg]):
        process = stack.enter_context(sp.Popen(command))
        stack.callback(process.terminate)
    sp.run([probe, *group], timeout=15, check=True)
