// -*- mode: c++ -*-

#pragma once

#include <aerial_robot_control/flight_navigation.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <sensor_msgs/JointState.h>
#include <std_srvs/SetBool.h>

namespace aerial_robot_navigation
{
/*
  Navigator for orochi_hx

  landing process (same as DragonNavigator::landingProcess):
    when the land command is received, the robot first hovers at the current height (PRE_LAND_STATE), and makes
    itself level, i.e.,
      - the roll joints become zero (the yaw joints keep the current angles)
          default mode       : male_roll{i} = female_roll{i} = 0 (via "joints_ctrl")
          full vectoring mode: joint_roll{i} (= male_roll{i} + female_roll{i}) = 0 (via "joint_roll_ctrl")
      - the roll and pitch of the baselink become zero (via "final_target_baselink_rpy", full vectoring mode only)
    after that, the robot goes back to LAND_STATE and descends.

  servo torque process:
    enable the torque of all servos ("joints" and "gimbals" groups of servo_bridge) when arming (ARM_ON_STATE),
    and disable it when the motors are disarmed after landing or halt (ARM_OFF_STATE).
    NOTE: not in STOP_STATE, since the controller still sends "gimbals_ctrl" until the ack from spinal, and spinal
          enables the torque again when it receives a target angle.
*/
class OrochiHxNavigator : public BaseNavigator
{
public:
  OrochiHxNavigator();
  ~OrochiHxNavigator() = default;

  void initialize(ros::NodeHandle nh, ros::NodeHandle nhp,
                  boost::shared_ptr<aerial_robot_model::RobotModel> robot_model,
                  boost::shared_ptr<aerial_robot_estimation::StateEstimator> estimator, double loop_du) override;

  void update() override;

  // addtional state
  static constexpr uint8_t PRE_LAND_STATE = 0x20;

private:
  ros::Publisher joint_control_pub_;          // to servo bridge
  ros::Publisher joint_roll_control_pub_;     // to OrochiHxFullVectoringController
  ros::Publisher target_baselink_rpy_pub_;    // to OrochiHxFullVectoringController

  void reset() override;
  bool isInflightState() override;
  void rosParamInit() override;

  void landingProcess();
  void sendLevelCommand();
  bool isLevel();

  void servoTorqueProcess();
  bool setServoTorque(bool enable);

  /* landing process */
  bool full_vectoring_mode_;
  bool level_flag_;
  double level_cmd_stamp_;
  sensor_msgs::JointState level_shape_msg_;       // default mode
  sensor_msgs::JointState level_joint_roll_msg_;  // full vectoring mode

  /* rosparam */
  double level_joint_thresh_;     // [rad]
  double level_baselink_thresh_;  // [rad]
  double level_cmd_interval_;     // [sec]

  /* servo torque */
  bool servo_torque_;
  ros::ServiceClient joints_torque_client_;
  ros::ServiceClient gimbals_torque_client_;
  std::string joints_torque_control_srv_name_;
  std::string gimbals_torque_control_srv_name_;
};
};  // namespace aerial_robot_navigation
