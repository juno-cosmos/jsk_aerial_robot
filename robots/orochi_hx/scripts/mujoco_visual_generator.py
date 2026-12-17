#!/usr/bin/env python3
"""Replace the visual stl of the generated MuJoCo models by colored obj files.

This script is executed after mujoco_ros_utils/mujoco_model_generator.py with the same config
file. It converts the dae of the visual tags in urdf to obj by blender, and inserts them in
robot.xml instead of the stl.
MuJoCo ignores mtl and allows only one material per geom, so a dae is divided into one obj
per color, and the colors are written as materials in robot.xml.

Collision geoms (class="collision") made by mujoco_collision_generator.py are not changed.
The two scripts are independent, and can be executed in any order.
To get back to the stl, run mujoco_model_generator.py again.
"""

import argparse
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from xml.dom import minidom

import rospkg
import yaml

# class of the geoms made by mujoco_collision_generator.py
COLLISION_CLASS = "collision"

# obj / mesh / geom for each color: <original name>_color_<index>
COLOR_SUFFIX = "_color_"
COLOR_PATTERN = re.compile(COLOR_SUFFIX + r"\d+$")

# the obj exporter and auto smooth used in BLENDER_SCRIPT are removed in blender 4.x
BLENDER_MAJOR_VERSION = 3

# executed in blender: blender --python-expr BLENDER_SCRIPT -- input.dae output_prefix
BLENDER_SCRIPT = """
import bpy, json, math, re, sys
from mathutils import Matrix

dae_path, output_prefix = sys.argv[sys.argv.index("--") + 1:]

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.collada_import(filepath=dae_path)

# blender rotates the model according to up_axis, but the stl files (and rviz) ignore it.
# cancel the rotation to keep the coordinates of the urdf link
with open(dae_path, errors="ignore") as f:
    up_axis = re.search(r"<up_axis>\\s*(\\w+)\\s*</up_axis>", f.read())
up_axis = up_axis.group(1) if up_axis else "Y_UP"
if up_axis == "Y_UP":
    cancel_rotation = Matrix.Rotation(math.radians(-90), 4, "X")
elif up_axis == "Z_UP":
    cancel_rotation = Matrix.Identity(4)
else:
    raise RuntimeError("unsupported up_axis: " + up_axis)


def get_color(material):
    if material is None:
        return (0.5, 0.5, 0.5, 1.0)
    color = material.diffuse_color
    if material.use_nodes:
        for node in material.node_tree.nodes:
            if node.type == "BSDF_PRINCIPLED":
                color = node.inputs["Base Color"].default_value
    return tuple(round(c, 4) for c in color)


# collect triangles for each color
groups = {}
for obj in [o for o in bpy.context.scene.objects if o.type == "MESH"]:
    matrix = cancel_rotation @ obj.matrix_world
    vertices = [matrix @ v.co for v in obj.data.vertices]
    materials = list(obj.data.materials) or [None]
    index_maps = {}
    for polygon in obj.data.polygons:
        color = get_color(materials[min(polygon.material_index, len(materials) - 1)])
        group_vertices, group_faces = groups.setdefault(color, ([], []))
        index_map = index_maps.setdefault(color, {})
        face = []
        for i in polygon.vertices:
            if i not in index_map:
                index_map[i] = len(group_vertices)
                group_vertices.append(vertices[i])
            face.append(index_map[i])
        group_faces.append(face)
bpy.ops.object.select_all(action="DESELECT")

# export one obj for each color
result = []
for index, (color, (vertices, faces)) in enumerate(groups.items()):
    mesh = bpy.data.meshes.new("mesh")
    mesh.from_pydata(vertices, [], faces)
    mesh.polygons.foreach_set("use_smooth", [True] * len(faces))
    mesh.use_auto_smooth = True  # keep sharp edges
    mesh.auto_smooth_angle = math.radians(30)
    material = bpy.data.materials.new("color")
    material.use_nodes = False
    material.diffuse_color = color
    mesh.materials.append(material)
    obj = bpy.data.objects.new("mesh", mesh)
    bpy.context.scene.collection.objects.link(obj)
    obj.select_set(True)
    path = output_prefix + str(index) + ".obj"
    bpy.ops.export_scene.obj(filepath=path, use_selection=True, use_triangles=True, use_uvs=False,
                             axis_forward="Y", axis_up="Z")
    obj.select_set(False)
    result.append({"file": path, "rgba": color})
with open(output_prefix + "list.json", "w") as f:
    json.dump(result, f)
"""

rospack = rospkg.RosPack()


def run_xacro(input_path):
    result = subprocess.run(["rosrun", "xacro", "xacro", input_path], stdout=subprocess.PIPE, check=True)
    return ET.fromstring(result.stdout)


def to_str(values):
    return " ".join("{:.9g}".format(v) for v in values)


def resolve_mesh_path(filename):
    prefix = "package://"
    if filename.startswith(prefix):
        package, path = filename[len(prefix):].split("/", 1)
        return os.path.join(rospack.get_path(package), path)
    if filename.startswith("file://"):
        return filename[len("file://"):]
    return filename


def check_blender_version():
    """exit with error if the supported version of blender is not installed"""
    required = "blender {}.x is required".format(BLENDER_MAJOR_VERSION)
    try:
        result = subprocess.run(["blender", "--version"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                universal_newlines=True)
    except FileNotFoundError:
        sys.exit("Error! {}, but blender is not found.".format(required))
    version = re.search(r"^Blender (\d+)\.(\d+\S*)", result.stdout, re.MULTILINE)
    if version is None:
        sys.exit("Error! {}, but failed to get the version:\n{}".format(required, result.stdout))
    if int(version.group(1)) != BLENDER_MAJOR_VERSION:
        sys.exit("Error! {}, but the installed version is {}.{}.".format(required, *version.groups()))


def convert_dae_to_color_obj(dae_path, output_dir):
    """convert dae to obj files divided by color, and return the list of {file, rgba}"""
    stem = os.path.splitext(os.path.basename(dae_path))[0]
    output_prefix = os.path.join(output_dir, stem + COLOR_SUFFIX)
    print("convert {} to obj".format(dae_path))
    cmd = ["blender", "--background", "--factory-startup", "--python-exit-code", "1",
           "--python-expr", BLENDER_SCRIPT, "--", dae_path, output_prefix]
    result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    list_path = output_prefix + "list.json"
    if result.returncode != 0 or not os.path.isfile(list_path):
        sys.exit("{}\nblender failed to convert {}".format(result.stdout, dae_path))
    with open(list_path) as f:
        objs = json.load(f)
    if not objs:
        sys.exit("no mesh is found in " + dae_path)
    return objs


def replace_visual_geoms(mujoco_root, geoms, new_geoms):
    """replace sibling geoms by new_geoms at the position of the first one"""
    parent_map = {child: parent for parent in mujoco_root.iter() for child in parent}
    body = parent_map[geoms[0]]
    index = list(body).index(geoms[0])
    for geom in geoms:
        body.remove(geom)
    for i, geom in enumerate(new_geoms):
        body.insert(index + i, geom)


def restore_stl_visuals(mujoco_root, workdir_path):
    """undo apply_color_visuals of the previous execution"""
    asset = mujoco_root.find("asset")
    if asset is None:
        return

    for body in list(mujoco_root.iter("body")):
        groups = {}
        for geom in body.findall("geom"):
            if COLOR_PATTERN.search(geom.get("name", "")):
                groups.setdefault(COLOR_PATTERN.sub("", geom.attrib["name"]), []).append(geom)
        for name, geoms in groups.items():
            attrib = dict(geoms[0].attrib, name=name, mesh=COLOR_PATTERN.sub("", geoms[0].attrib["mesh"]))
            del attrib["material"]
            replace_visual_geoms(mujoco_root, geoms, [ET.Element("geom", attrib)])

    mesh_names = {mesh.get("name") for mesh in asset.findall("mesh")}
    for elem in list(asset):
        name = elem.get("name", "")
        if elem.tag == "material" and name.startswith("color_"):
            asset.remove(elem)
        elif elem.tag == "mesh" and COLOR_PATTERN.search(name):
            asset.remove(elem)
            base_name = COLOR_PATTERN.sub("", name)
            if base_name not in mesh_names:
                mesh_names.add(base_name)
                stl_name = COLOR_PATTERN.sub("", os.path.splitext(elem.attrib["file"])[0]) + ".stl"
                if not os.path.isfile(os.path.join(workdir_path, stl_name)):
                    sys.exit("{} is not found in {}. Please run mujoco_model_generator.py again.".format(
                        stl_name, workdir_path))
                attrib = {"name": base_name, "file": stl_name}
                if "scale" in elem.attrib:
                    attrib["scale"] = elem.attrib["scale"]
                ET.SubElement(asset, "mesh", attrib)

    for path in glob.glob(os.path.join(workdir_path, "*" + COLOR_SUFFIX + "*")):
        if re.search(COLOR_SUFFIX + r"\d+\.(obj|mtl)$", path):
            os.remove(path)


def apply_color_visuals(urdf_root, mujoco_root, workdir_path, obj_dir, obj_cache):
    """replace the stl of visual geoms by the obj files converted from dae, and return the number of replaced geoms"""
    asset = mujoco_root.find("asset")
    if asset is None:
        return 0

    # mujoco_model_generator.py names stl after the original mesh
    dae_paths = {}
    for mesh in urdf_root.findall("link/visual/geometry/mesh"):
        path = resolve_mesh_path(mesh.attrib["filename"])
        stem, ext = os.path.splitext(os.path.basename(path))
        if ext.lower() == ".dae":
            dae_paths[stem] = path

    # geoms have no class if mujoco_collision_generator.py is not executed yet
    visual_geoms = [g for g in mujoco_root.iter("geom") if g.get("class") != COLLISION_CLASS and "mesh" in g.attrib]
    collision_meshes = {g.get("mesh") for g in mujoco_root.iter("geom") if g.get("class") == COLLISION_CLASS}
    material_names = set()
    count = 0
    for stl_mesh in asset.findall("mesh"):
        mesh_name = stl_mesh.attrib["name"]
        geoms = [g for g in visual_geoms if g.attrib["mesh"] == mesh_name]
        if not geoms:
            continue
        stem = os.path.splitext(stl_mesh.attrib["file"])[0]
        if stem not in dae_paths:
            print("{} is not made from dae, keep it without color".format(stl_mesh.attrib["file"]))
            continue

        dae_path = dae_paths[stem]
        if dae_path not in obj_cache:
            obj_cache[dae_path] = convert_dae_to_color_obj(dae_path, obj_dir)

        materials = []
        for i, obj in enumerate(obj_cache[dae_path]):
            shutil.copy(obj["file"], workdir_path)
            shutil.copy(os.path.splitext(obj["file"])[0] + ".mtl", workdir_path)
            # inertia="shell": parts of one color can be too thin to calculate volume.
            # it does not affect the dynamics because inertial is given for each body
            attrib = {"name": mesh_name + COLOR_SUFFIX + str(i), "file": os.path.basename(obj["file"]),
                      "inertia": "shell"}
            if "scale" in stl_mesh.attrib:
                attrib["scale"] = stl_mesh.attrib["scale"]
            ET.SubElement(asset, "mesh", attrib)

            material = "color_" + "".join("{:02x}".format(round(c * 255)) for c in obj["rgba"])
            if material not in material_names:
                material_names.add(material)
                ET.SubElement(asset, "material", {"name": material, "rgba": to_str(obj["rgba"])})
            materials.append(material)

        for geom in geoms:
            replace_visual_geoms(mujoco_root, [geom], [
                ET.Element("geom", dict(geom.attrib, name=geom.attrib["name"] + COLOR_SUFFIX + str(i),
                                        mesh=mesh_name + COLOR_SUFFIX + str(i), material=material))
                for i, material in enumerate(materials)])
        count += len(geoms)
        if mesh_name not in collision_meshes:
            asset.remove(stl_mesh)
    return count


def write_xml(root, path):
    xmlstr = minidom.parseString(ET.tostring(root)).toprettyxml(indent="  ")
    with open(path, "w") as f:
        f.write("\n".join(line for line in xmlstr.splitlines() if line.strip()) + "\n")


def main():
    parser = argparse.ArgumentParser(description="Replace the visual stl of the generated MuJoCo models by colored obj")
    parser.add_argument("config", help="absolute path to config file (same as mujoco_model_generator.py)")
    args = parser.parse_args()

    # check before any file is changed
    check_blender_version()

    with open(args.config) as f:
        config = yaml.safe_load(f)

    obj_cache = {}  # the same dae is converted only once
    with tempfile.TemporaryDirectory() as obj_dir:
        for package in config["package"]:
            pkg_path = rospack.get_path(package)
            for input_path, filename in zip(config[package]["input"], config[package]["filename"]):
                workdir_path = os.path.join(pkg_path, "mujoco", filename)
                mujoco_path = os.path.join(workdir_path, "robot.xml")
                if not os.path.isfile(mujoco_path):
                    sys.exit("{} is not found. Please run mujoco_model_generator.py first.".format(mujoco_path))

                # robot.urdf in workdir has already lost the path to dae, so expand xacro again
                urdf_root = run_xacro(os.path.join(pkg_path, input_path))
                mujoco_root = ET.parse(mujoco_path).getroot()
                restore_stl_visuals(mujoco_root, workdir_path)
                count = apply_color_visuals(urdf_root, mujoco_root, workdir_path, obj_dir, obj_cache)
                write_xml(mujoco_root, mujoco_path)
                print("{}: {} visual geoms are replaced by colored obj".format(mujoco_path, count))


if __name__ == "__main__":
    main()
