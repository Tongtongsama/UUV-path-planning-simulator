# UUV ↔ LOTUSim Interaction Demo v2.1

> **Language / 语言:** **English (current)** · [中文版（Chinese version）](https://github.com/Tongtongsama/UUV-path-planning-simulator/blob/final-delivery/delivery/lotusim_demo_v2/README.md)

## Windows + NixOS: step-by-step launch

1. Extract the package to `\\wsl.localhost\NixOS\home\nixos` to obtain the
   `uuv_lotusim_demo_v2_1` directory. Do not overwrite an older demo directory.
2. Open PowerShell and enter `wsl -d NixOS`.
3. In the NixOS terminal, run:

```bash
cd ~/uuv_lotusim_demo_v2_1
bash run.sh
```

4. Wait until the terminal prints `All UUVs created and state feedback received`;
   Gazebo then opens automatically. Do not start a separate LOTUSim server or
   the web demo.
5. The scene should contain an orange UUV, grey baffles and a green path. In the
   Entity Tree, `replay_..._scene` and `replay_..._approach` are two sibling
   models; the UUV is not under the scene's `base_link`.
6. A 15 s loading window is reserved by default, followed by about 98 s of
   replay and a final hold. Press Ctrl+C in the launch terminal to exit and save
   the records.

v2.1 changes the standalone demo sequence to **start server → create all models
→ confirm state feedback → start GUI → replay**, avoiding missing models when
they are inserted during the GUI's first synchronisation. The GUI helper
plugin's instruction panel is collapsed.

`--start-delay 30` reserves more loading time on slower machines. If the GUI is
still sluggish, use the headless recording mode described below; this fix does
not guarantee GPU or remote-desktop performance.

Connecting to an existing server does not restart the other side's GUI. This
startup-order fix applies to the default standalone demo mode.

This package targets machines that already have LOTUSim. The first demo
**creates a UUV and baffles in LOTUSim, drives historical poses and receives
real pose feedback**. The second demo **sends real xdyn open-loop actuator
pulses and receives full state feedback**. Online planning / PID obstacle-
avoidance closed loops are not implemented here and must not be conflated with
these demos.

## Recommended: use an existing installation

Enter an already-sourced LOTUSim/ROS environment (it must be able to import
`rclpy` and `lotusim_msgs`), extract the package and `cd` into this directory:

```bash
bash run-local.sh
```

This starts a standalone scene: an orange torpedo-shaped UUV (white nose, tail
fins and a stylised propeller), grey baffles and a green reference path. The UUV
shape is enlarged for display only; it is not an identified LRAUV and does not
represent collision dimensions. The default camera looks at the x–z scene and
motion starts after 15 s. Every two seconds the terminal prints the actual
LOTUSim pose feedback and simulation time. The replay lasts about 98.3 s and
holds the final pose; Ctrl+C cleans up. `--auto-close` closes automatically, and
`--compare` also shows the blue P1 arm.

## LOTUSim/Gazebo already open: connect only, do not start a server

Keep the existing world running and close any active web demo. Run in the same
`ROS_DOMAIN_ID` and ROS environment:

```bash
bash run-local.sh --connect-existing
# If the world's ROS namespace is not /lotusim, append --namespace /actual_namespace
```

This mode requires the existing services `/lotusim/mas_cmd_array`, the topic
`/lotusim/poses`, and the SceneBroadcaster required by the GUI. The package
creates entities with a random prefix and deletes only those entities on exit;
it does not shut down the existing server. This mode does not modify the
existing camera. In the Entity Tree, select `replay_..._scene` → Move To, or
select `replay_..._approach` to follow the vehicle.

If LOTUSim is installed but the ROS Python environment is unavailable, use the
Nix entry point below to provide the client dependencies:

```bash
bash run.sh --connect-existing
```

The client and server must use compatible `lotusim_msgs`; arbitrary older
LOTUSim versions are not guaranteed to interoperate.

## One-command pinned environment for Nix users

If you normally use `nix run github:naval-group/LOTUSim`, run:

```bash
bash run.sh
```

It reuses matching dependencies already present in the local Nix store and
downloads pinned versions only when needed; it does not modify an existing
LOTUSim installation. Requirements: x86_64 Linux / NixOS WSL2, Nix and working
GUI display support. Native Windows and ARM are not supported. There is no need
to copy the full project or the original experiment library, and no need to run
the web UI.

## Second demo: prove that control input produces motion through dynamics

This uses a separate new world, does not connect to an existing server, does not
send MOVE commands and does not read a frozen trajectory:

```bash
# Recommended: headless check, automatic acceptance after 8 s of simulation
bash run.sh --dynamics --headless --auto-close --case surge_positive
# Optional GUI pitch pulse (the vehicle is still the original synthetic test model at this stage)
bash run.sh --dynamics --case pitch_positive
```

A native environment must additionally provide `xdyn-for-cs` and Python
`websockets` to use the dynamics mode of `run-local.sh`. Ideal thrust is in N,
not RPM. State includes position, quaternion, three-axis linear/angular
velocity, simulation time and the actual input. `passed=true` in
`acceptance.json` means the direction, timing and feedback acceptance checks
passed; it does not mean the real vehicle has been identified or that PID
development is complete.

## Acceptance and demonstration scope

All outputs go to `runs/<unique timestamp>/` and never overwrite earlier
results. For trajectory replay, `recording/summary.json` should report
`completed`, `gazebo_observed=true` and non-zero command/observation counts.
`commands.csv` contains the sent poses, while `gazebo_poses.csv` contains the
poses returned by LOTUSim; historical control curves are not live control
output. Terminal feedback must change as the vehicle moves. P1 TIMEOUT /
APPROACH SUCCESS are frozen experiment conclusions. `OPEN_DEMO.html` is only a
no-install fallback view of historical records; it is not proof of LOTUSim
interaction.

If the GUI is slow, use `--headless --auto-close` to verify communication and
recording. Do not treat rendering smoothness as evidence of correct dynamics.
The package includes manifest verification, hashes of the original evidence
sources and the license. It does not send messages or upload experiment
results.
