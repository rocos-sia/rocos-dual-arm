"""Install, relocate and consume the robot SDK without including repository headers."""
import os
from pathlib import Path
import subprocess as sp
import sys
import tempfile
import uuid
from contextlib import ExitStack

build, deps = (Path(x).resolve() for x in sys.argv[1:3])
with tempfile.TemporaryDirectory() as tmp, ExitStack() as stack:
    root = Path(tmp)
    stage = root / "stage"
    prefix = root / "relocated"
    sp.run(["cmake", "--install", build, "--prefix", stage], check=True)
    stage.rename(prefix)
    (root / "CMakeLists.txt").write_text("""
cmake_minimum_required(VERSION 3.22)
project(consumer LANGUAGES CXX)
find_package(rocos_robot 2 CONFIG REQUIRED)
add_executable(consumer consumer.cpp)
target_link_libraries(consumer PRIVATE rocos::robot rocos::hands)
""")
    (root / "consumer.cpp").write_text("""
#include <rocos/robot.hpp>
#include <rocos/hands.hpp>
int main(int argc, char **argv) {
    rocos::comm::Node node({172, "observer", argv[1], {"127.0.0.1"}});
    rocos::hands::Hand hand(node, rocos::hands::Side::left);
    if (hand.inspect().snapshot().dof()!=16) return 1;
    rocos::robot::RobotClient client(172,argv[1]);
    auto state=client.acquire(4);
    rocos::robot::RobotAction a;
    a.mask(4); a.q(state.reference());
    client.send_action(a);
    return client.finish().normal()?0:2;
}
""")
    env = dict(os.environ, CMAKE_PREFIX_PATH=f"{prefix}:{deps}",
               LD_LIBRARY_PATH=f"{deps}/lib:{prefix}/lib",
               PYTHONPATH=str(next(prefix.glob("lib*/python*/site-packages"))))
    def run(*args):
        sp.run(args, check=True, env=env, cwd=root, timeout=45)
    run("cmake", "-S", ".", "-B", "build", "-G", "Ninja")
    run("cmake", "--build", "build")
    ns = "pkg_" + uuid.uuid4().hex
    for cmd, args in [("rocos_hand_node", [prefix / "share/rocos_robot/devices/l20_left.yaml"]),
                      ("rocos_coordinator", [])]:
        p = stack.enter_context(sp.Popen([prefix / "bin" / cmd, "172", ns, *args, "--sim"], env=env, cwd=root))
        stack.callback(p.terminate)
    run("build/consumer", ns)
    run(sys.executable, "-c", """
import sys, rocos_robot
assert 'relocated' in rocos_robot.__file__
r = rocos_robot.RobotClient(172, sys.argv[1])
with r.control(4):
    r.send_action(r.get_observation().reference)
assert r.get_observation().normal
""", ns)
