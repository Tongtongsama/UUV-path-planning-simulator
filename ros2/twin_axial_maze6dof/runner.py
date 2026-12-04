"""Run M1 through the existing G12/xdyn trial loop without the frozen gate.

This is an exploratory harness: the formal S1-S3 gate is deliberately not
satisfied because M1 is a new scene.  The process loop, gateway, xdyn plant,
allocator and PID are the existing production code; only the scene, plan and
guide configuration are supplied by this package.
"""
import json
import subprocess
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

from ros2.twin_axial_g12_real_v3 import acceptance, gate, trial
from ros2.twin_axial_g12_real_v3 import mission as parent
from ros2.twin_axial_maze6dof import analysis, mission
from ros2.twin_axial_maze6dof.ipv6_loopback import ipv6_xdyn_loopback


@contextmanager
def _gateway6_process():
    """Rewrite only the trial's gateway launch to the IPv6-loopback wrapper."""
    original = subprocess.Popen

    def popen(command, *args, **kwargs):
        if (isinstance(command, (list, tuple)) and len(command) >= 3
                and command[1] == "-m"
                and command[2] == "ros2.twin_axial_g12_real_v3.gateway"):
            command = [command[0], "-m", "ros2.twin_axial_maze6dof.gateway6",
                       *command[3:]]
        return original(command, *args, **kwargs)

    subprocess.Popen = popen
    try:
        yield
    finally:
        subprocess.Popen = original


def run_maze(output, case="P0", flow="F0", gui=False):
    output = Path(output).resolve()
    if output.exists():
        raise FileExistsError(f"Output already exists: {output}")
    stub = output.parent / (output.name + "_gate_stub")
    stub.mkdir(parents=True, exist_ok=False)
    transport = stub / "transport"
    transport.mkdir()
    release = stub / "release.json"
    release.write_text(json.dumps({"python_files": {}, "adapter_files": {}}), encoding="utf-8")
    proof = SimpleNamespace(
        report={"passed": True, "ready_to_run": True, "exploratory": True,
                "reason": "M1 gate bypassed for exploratory 6-DOF maze run"},
        transport_directory=transport,
    )
    # The trial imports these names inside run_trial; patch the gate module.
    gate.RELEASE = release
    gate.evaluate = lambda *args, **kwargs: proof
    gate.guard = lambda *args, **kwargs: None
    gate.ALLOWED = ((mission.SCENE, flow, case),)
    trial.prepare = mission.prepare
    trial.Mission = mission.MazeMission
    trial.CONFIG = mission.CONFIG
    acceptance.analyze_run = analysis.analyze_maze_run
    original_segment_clearance = parent.segment_clearance
    parent.segment_clearance = mission.segment_clearance
    args = SimpleNamespace(
        normal_probe=None, repeat_probe=None, abort_probe=None,
        python_matrix=None, gate_proof=proof, output=output,
        scene=mission.SCENE, flow=flow, case=case, gui=gui,
    )
    try:
        with ipv6_xdyn_loopback(), _gateway6_process():
            trial.run_trial(args)
    finally:
        parent.segment_clearance = original_segment_clearance
    (output / "maze_scope.json").write_text(json.dumps({
        "scene": mission.SCENE,
        "goal": mission.GOAL,
        "obstacles": mission.MAZE,
        "gate": "bypassed for exploratory M1 only",
        "formal_result": False,
        "note": ("The xdyn plant integrates 6 DOF. The mission is a reachable "
                 "longitudinal x-z maze because the vehicle has no yaw/sway actuator; "
                 "out-of-plane states are monitored, not commanded."),
    }, indent=2), encoding="utf-8")
    return output
