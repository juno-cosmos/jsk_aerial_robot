#!/usr/bin/env python3
"""Per-link hover thrust distribution of orochi_hx from a flight bag -> data/hover_thrust.json.

Reads /orochi_hx/four_axes/command (base_thrust) and takes the median of each rotor
over the samples whose total thrust is > 50 % of the maximum (= hovering / flying).

usage: source ~/aerial_robot_ws/devel/setup.bash; python3 2_hover_thrust_from_bag.py [bag]
"""
import json
import os
import sys

import numpy as np
import rosbag

from common import OROCHI_HOVER_BAG, DATA_DIR


def main():
    bag_path = sys.argv[1] if len(sys.argv) > 1 else OROCHI_HOVER_BAG
    thrust = []
    with rosbag.Bag(bag_path) as bag:
        for _, msg, _ in bag.read_messages(["/orochi_hx/four_axes/command"]):
            thrust.append(list(msg.base_thrust))
    thrust = np.array(thrust)
    total = thrust.sum(axis=1)
    hover = thrust[total > 0.5 * total.max()]
    per_rotor = np.median(hover, axis=0)
    ratio = per_rotor / per_rotor.sum()
    print("bag:", os.path.basename(bag_path))
    print("total thrust median [N]:", float(np.median(hover.sum(axis=1))))
    print("per rotor median [N]:", per_rotor.round(3).tolist())
    print("ratio:", ratio.round(4).tolist())
    os.makedirs(DATA_DIR, exist_ok=True)
    with open(os.path.join(DATA_DIR, "hover_thrust.json"), "w") as f:
        json.dump({"bag": os.path.basename(bag_path),
                   "total": float(np.median(hover.sum(axis=1))),
                   "per_rotor": per_rotor.tolist(),
                   "ratio": ratio.tolist()}, f, indent=2)


if __name__ == "__main__":
    main()
