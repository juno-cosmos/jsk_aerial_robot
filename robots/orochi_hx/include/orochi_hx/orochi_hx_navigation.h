// -*- mode: c++ -*-

#pragma once

#include <aerial_robot_control/flight_navigation.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <sensor_msgs/JointState.h>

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
};
};  // namespace aerial_robot_navigation
