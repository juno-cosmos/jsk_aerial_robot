#!/usr/bin/env python3
"""Expand URDF xacro and sum link masses (link/inertial/mass) -> data/mass.json.

usage: source ~/aerial_robot_ws/devel/setup.bash; python3 1_robot_mass.py
"""
import json
import os
import subprocess
import xml.etree.ElementTree as ET

from common import URDF, DATA_DIR


def urdf_mass(xacro_path):
    xml = subprocess.run(["xacro", xacro_path], check=True, capture_output=True, text=True).stdout
    root = ET.fromstring(xml)
    links = [(l.get("name"), float(l.find("inertial/mass").get("value")))
             for l in root.findall("link") if l.find("inertial/mass") is not None]
    total = sum(m for _, m in links)
    battery = sum(m for n, m in links if "battery" in n)
    thrust_num = len([n for n, _ in links if n.startswith("thrust")])
    return {"total": total, "battery": battery, "thrust_links": thrust_num}


def main():
    os.makedirs(DATA_DIR, exist_ok=True)
    result = {k: urdf_mass(v) for k, v in URDF.items()}
    for k, v in result.items():
        print(f"{k:15s} total {v['total']:.3f} kg  battery {v['battery']:.3f} kg  thrust links {v['thrust_links']}")
    with open(os.path.join(DATA_DIR, "mass.json"), "w") as f:
        json.dump(result, f, indent=2)


if __name__ == "__main__":
    main()
