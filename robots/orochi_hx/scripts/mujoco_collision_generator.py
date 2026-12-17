#!/usr/bin/env python3
"""Reflect the collision tags of the original urdf in the generated MuJoCo models.

mujoco_ros_utils/mujoco_model_generator.py replaces every collision by the visual mesh.
This script is executed after it with the same config file, and rewrites robot.xml so that
each body has
  - visual geoms    (class="visual"):    the meshes as they are, without contact
  - collision geoms (class="collision"): the primitives / meshes of the collision tags in urdf

The meshes for visual are not changed. Use mujoco_visual_generator.py to replace them by colored obj.
The two scripts are independent, and can be executed in any order.
"""

import argparse
import math
import os
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from xml.dom import minidom

import rospkg
import yaml

VISUAL_CLASS = "visual"
COLLISION_CLASS = "collision"

# contype/conaffinity of collision are same as mujoco_model_generator.py:
# contact with the ground (contype=1, conaffinity=1), but no self collision.
DEFAULT_GEOMS = {
    VISUAL_CLASS: {"contype": "0", "conaffinity": "0", "group": "2"},
    COLLISION_CLASS: {"contype": "1", "conaffinity": "0", "group": "3", "rgba": "1 0 0 0.75"},
}

rospack = rospkg.RosPack()


def run_xacro(input_path):
    result = subprocess.run(["rosrun", "xacro", "xacro", input_path], stdout=subprocess.PIPE, check=True)
    return ET.fromstring(result.stdout)


def to_floats(text):
    return [float(v) for v in text.split()]


def to_str(values):
    return " ".join("{:.9g}".format(v) for v in values)


def rpy_to_quat(rpy):
    """urdf rpy (fixed axis) to mujoco quat (w x y z)"""
    cr, cp, cy = [math.cos(v / 2) for v in rpy]
    sr, sp, sy = [math.sin(v / 2) for v in rpy]
    return [cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy]


def resolve_mesh_path(filename):
    prefix = "package://"
    if filename.startswith(prefix):
        package, path = filename[len(prefix):].split("/", 1)
        return os.path.join(rospack.get_path(package), path)
    if filename.startswith("file://"):
        return filename[len("file://"):]
    return filename


def copy_mesh_as_stl(filepath, workdir_path):
    """put the stl of the mesh in workdir, and return its filename"""
    base, ext = os.path.splitext(filepath)
    if ext.lower() == ".stl":
        candidates = [filepath]
    elif ext.lower() == ".dae":
        candidates = [base + ".stl", base + ".STL"]
    else:
        raise ValueError("unsupported collision mesh: " + filepath)

    for stl_path in candidates:
        if os.path.isfile(stl_path):
            shutil.copy(stl_path, workdir_path)
            return os.path.basename(stl_path)
    if ext.lower() == ".stl":
        raise FileNotFoundError(filepath)

    sys.path.append(os.path.join(rospack.get_path("mujoco_ros_utils"), "scripts"))
    from convert import convert_dae_to_stl
    stl_name = os.path.basename(base) + ".stl"
    convert_dae_to_stl(filepath, os.path.join(workdir_path, stl_name))
    return stl_name


def add_mesh_asset(mujoco_root, mesh, workdir_path):
    """register the collision mesh in asset, and return its name"""
    attrib = {"file": copy_mesh_as_stl(resolve_mesh_path(mesh.attrib["filename"]), workdir_path)}
    if "scale" in mesh.attrib:
        attrib["scale"] = to_str(to_floats(mesh.attrib["scale"]))

    asset = mujoco_root.find("asset")
    if asset is None:
        asset = ET.Element("asset")
        mujoco_root.insert(0, asset)

    # reuse the same mesh (e.g. the one for visual)
    names = set()
    for elem in asset.findall("mesh"):
        name = elem.get("name", os.path.splitext(elem.attrib["file"])[0])
        names.add(name)
        if {k: v for k, v in elem.attrib.items() if k != "name"} == attrib:
            return name

    base_name = os.path.splitext(attrib["file"])[0] + "_collision"
    name = base_name
    index = 1
    while name in names:
        name = "{}_{}".format(base_name, index)
        index += 1
    ET.SubElement(asset, "mesh", dict(name=name, **attrib))
    return name


def create_collision_geom(mujoco_root, collision, name, workdir_path):
    geom = ET.Element("geom", {"name": name, "class": COLLISION_CLASS})

    shape = collision.find("geometry")[0]
    geom.set("type", shape.tag)
    # urdf uses full length, while mujoco uses half length
    if shape.tag == "box":
        geom.set("size", to_str(v / 2 for v in to_floats(shape.attrib["size"])))
    elif shape.tag in ("cylinder", "capsule"):
        geom.set("size", to_str([float(shape.attrib["radius"]), float(shape.attrib["length"]) / 2]))
    elif shape.tag == "sphere":
        geom.set("size", to_str([float(shape.attrib["radius"])]))
    elif shape.tag == "mesh":
        geom.set("mesh", add_mesh_asset(mujoco_root, shape, workdir_path))
    else:
        raise ValueError("unsupported collision geometry '{}' in {}".format(shape.tag, name))

    origin = collision.find("origin")
    if origin is not None:
        xyz = to_floats(origin.get("xyz", "0 0 0"))
        rpy = to_floats(origin.get("rpy", "0 0 0"))
        if any(xyz):
            geom.set("pos", to_str(xyz))
        if any(rpy):
            geom.set("quat", to_str(rpy_to_quat(rpy)))
    return geom


def add_default_classes(mujoco_root):
    default = mujoco_root.find("default")
    if default is None:
        default = ET.Element("default")
        compiler = mujoco_root.find("compiler")
        index = 0 if compiler is None else list(mujoco_root).index(compiler) + 1
        mujoco_root.insert(index, default)
    for class_name, attrib in DEFAULT_GEOMS.items():
        for elem in default.findall("default"):
            if elem.get("class") == class_name:
                default.remove(elem)
        ET.SubElement(ET.SubElement(default, "default", {"class": class_name}), "geom", attrib)


def process_xml(urdf_root, mujoco_root, workdir_path):
    """rewrite geoms in mujoco_root, and return the number of collision geoms"""
    add_default_classes(mujoco_root)

    bodies = {body.get("name"): body for body in mujoco_root.iter("body")}

    # existing geoms are made from visual. collision geoms exist only when this script is re-executed
    for body in bodies.values():
        for geom in body.findall("geom"):
            if geom.get("class") == COLLISION_CLASS:
                body.remove(geom)
                continue
            geom.set("class", VISUAL_CLASS)
            for key in ("contype", "conaffinity", "group"):
                geom.attrib.pop(key, None)

    # add collision geoms from urdf
    count = 0
    for link in urdf_root.findall("link"):
        link_name = link.attrib["name"]
        collisions = link.findall("collision")
        if not collisions:
            continue
        if link_name not in bodies:
            raise RuntimeError("link '{}' is not found as a body in mujoco model".format(link_name))
        body = bodies[link_name]

        # put collision geoms just after the visual geoms
        children = list(body)
        geom_indices = [i for i, elem in enumerate(children) if elem.tag == "geom"]
        body_indices = [i for i, elem in enumerate(children) if elem.tag == "body"]
        if geom_indices:
            index = geom_indices[-1] + 1
        else:
            index = body_indices[0] if body_indices else len(children)

        for i, collision in enumerate(collisions):
            default_name = link_name + "_collision" + ("" if len(collisions) == 1 else "_{}".format(i))
            geom = create_collision_geom(mujoco_root, collision, collision.get("name", default_name), workdir_path)
            body.insert(index + i, geom)
            count += 1
    return count


def write_xml(root, path):
    xmlstr = minidom.parseString(ET.tostring(root)).toprettyxml(indent="  ")
    with open(path, "w") as f:
        f.write("\n".join(line for line in xmlstr.splitlines() if line.strip()) + "\n")


def main():
    parser = argparse.ArgumentParser(description="Reflect the collision of urdf in the generated MuJoCo models")
    parser.add_argument("config", help="absolute path to config file (same as mujoco_model_generator.py)")
    args = parser.parse_args()

    with open(args.config) as f:
        config = yaml.safe_load(f)

    for package in config["package"]:
        pkg_path = rospack.get_path(package)
        for input_path, filename in zip(config[package]["input"], config[package]["filename"]):
            workdir_path = os.path.join(pkg_path, "mujoco", filename)
            mujoco_path = os.path.join(workdir_path, "robot.xml")
            if not os.path.isfile(mujoco_path):
                sys.exit("{} is not found. Please run mujoco_model_generator.py first.".format(mujoco_path))

            # robot.urdf in workdir has already lost the original collision, so expand xacro again
            urdf_root = run_xacro(os.path.join(pkg_path, input_path))
            mujoco_root = ET.parse(mujoco_path).getroot()
            count = process_xml(urdf_root, mujoco_root, workdir_path)
            write_xml(mujoco_root, mujoco_path)
            print("{}: {} collision geoms".format(mujoco_path, count))


if __name__ == "__main__":
    main()
