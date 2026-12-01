# Twin axial PID step bench

Uses the unchanged `uuv_twin_axial_v2` model and gateway. Independent adapter of the existing Python inner PID with joint-allocation back-calculation. No current, LOS or path planning.

启动和验收说明见原始开发目录。

```bash
bash ros2/twin_axial_pid/run-nix.sh suite --output artifacts/twin_axial_pid/new_suite
bash ros2/twin_axial_pid/run-nix.sh analyze artifacts/twin_axial_pid/new_suite
```
