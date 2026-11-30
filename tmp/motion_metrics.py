import json
import os

BASE = r"artifacts/twin_axial_motion/suite_recheck_20261031"
for case in ("straight", "depth_up", "depth_down", "state_loss", "stale_state", "command_loss"):
    a = json.load(open(os.path.join(BASE, case, "acceptance.json"), encoding="utf-8"))
    m = a.get("metrics", {})
    sp = m.get("speed", {})
    dp = m.get("depth", {})
    print(f"{case:14} pass={a['passed']}  "
          f"speed: settle={sp.get('settling_s')} mae={sp.get('final_5s_mae')} ov={sp.get('overshoot')}  "
          f"depth: settle={dp.get('settling_s')} mae={dp.get('final_5s_mae')} ov={dp.get('overshoot')}  "
          f"pitch={m.get('final_pitch_max_deg')}  sat={a.get('saturated_steps')}")
    z = m.get("zero_after_stamp_s")
    if z is not None:
        print(f"{'':14} zero_after_stamp_s={z}")
    extra = {k: v for k, v in m.items() if k not in ("speed", "depth", "final_pitch_max_deg", "forward_travel_m")}
    if extra:
        print(f"{'':14} {extra}")
