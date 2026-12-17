# Orochi Hexa

# How to use

In one terminal, run

`roslaunch orochi_hx bringup.launch real_machine:=false simulation:=True headless:=False demo:=False`

In another terminal, run

`rosrun aerial_robot_base keyboard_command.py`

In this terminal, input `r` to arm the quadrotor, then input `t` to takeoff. The quadrotor will takeoff and hover.

Input `l` to land the quadrotor.

## How to use robot_interface for orochi_hx

Instead of `keyboard_command.py`, you can use `robot_interface.py`

In another terminal, run

`rosrun orochi_hx robot_interface.py`

## How to generate MuJoCo model

### Requirement
- Blender 3.x (tested with 3.0.1): only for the `--color` option of `mujoco_collision_generator.py`. Blender 4.x or later is not supported.

### Usage
```bash
# generate
rosrun mujoco_ros_utils mujoco_model_generator.py $(rospack find orochi_hx)/config/mujoco_model.yaml

# replace collision meshes by the collision defined in urdf
rosrun orochi_hx mujoco_collision_generator.py $(rospack find orochi_hx)/config/mujoco_model.yaml
## (optional) add --color to use colored obj converted from dae for visual. see Requirement for the version of blender
# rosrun orochi_hx mujoco_collision_generator.py $(rospack find orochi_hx)/config/mujoco_model.yaml --color

sed -i -E 's/ actuatorfrcrange="[^"]*"//' mujoco/quad/*/robot.xml

# bringup
roslaunch orochi_hx bringup.launch real_machine:=false simulation:=True mujoco:=True headless:=False onboards_model:=full_vectoring_202610
```
