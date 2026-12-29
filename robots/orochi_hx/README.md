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
rosrun orochi_hx mujoco_visual_generator.py $(rospack find orochi_hx)/config/mujoco_model.yaml   # optional

sed -i -E 's/ actuatorfrcrange="[^"]*"//' mujoco/quad/*/robot.xml

# bringup
roslaunch orochi_hx bringup.launch real_machine:=false simulation:=True mujoco:=True headless:=False onboards_model:=full_vectoring_202610
```

## Jungle gym demo (MuJoCo, full vectoring mode)

The robot passes through the inside of a jungle gym (3 x 3 x 4 cells, bar diameter: 100 mm, distance between the center axes of the bars: 1000 mm) from the 1st tier to the 4th tier.

```bash
# bringup with the jungle gym
roslaunch orochi_hx bringup.launch real_machine:=false simulation:=True mujoco:=True headless:=False onboards_model:=full_vectoring_202610 mujoco_model:=$(rospack find orochi_hx)/mujoco/quad/full_vectoring_202610/scene_jungle_gym.xml

# in another terminal
rosrun orochi_hx demo_jungle_gym.py

# in another terminal, after the planning is finished
rostopic pub -1 /task_start std_msgs/Empty
```

To change the jungle gym, regenerate the scene and set the same values to the demo:

```bash
rosrun orochi_hx mujoco_jungle_gym_generator.py --pitch <pitch> --diameter <diameter>
rosrun orochi_hx demo_jungle_gym.py _jungle_gym/pitch:=<pitch> _jungle_gym/diameter:=<diameter>
```

NOTE: with the pitch of 0.8 m, the failsafe of spinal (too large roll / pitch angles) is sometimes triggered in front of the jungle gym, since the attitude estimated by spinal drifts in the simulation.
