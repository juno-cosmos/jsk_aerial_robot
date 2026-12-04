#include <orochi_hx/orochi_hx_navigation.h>
#include <orochi_hx/model/orochi_hx_full_vectoring_robot_model.h>

using namespace aerial_robot_model;
using namespace aerial_robot_navigation;

namespace
{
const std::string MALE_ROLL_PREFIX("male_roll");
const std::string FEMALE_ROLL_PREFIX("female_roll");
const std::string JOINT_ROLL_PREFIX("joint_roll");

bool startsWith(const std::string& str, const std::string& prefix)
{
  return str.compare(0, prefix.size(), prefix) == 0;
}
}  // namespace

OrochiHxNavigator::OrochiHxNavigator()
  : BaseNavigator(), full_vectoring_mode_(false), level_flag_(false), level_cmd_stamp_(0), servo_torque_(false)
{
}

void OrochiHxNavigator::initialize(ros::NodeHandle nh, ros::NodeHandle nhp,
                                   boost::shared_ptr<aerial_robot_model::RobotModel> robot_model,
                                   boost::shared_ptr<aerial_robot_estimation::StateEstimator> estimator,
                                   double loop_du)
{
  BaseNavigator::initialize(nh, nhp, robot_model, estimator, loop_du);

  /* the service names are read in rosParamInit(), which is called in BaseNavigator::initialize() */
  joints_torque_client_ = nh_.serviceClient<std_srvs::SetBool>(joints_torque_control_srv_name_);
  gimbals_torque_client_ = nh_.serviceClient<std_srvs::SetBool>(gimbals_torque_control_srv_name_);

  /* full vectoring mode: joint_roll{i} and the baselink rotation are handled by OrochiHxFullVectoringController */
  full_vectoring_mode_ = (boost::dynamic_pointer_cast<OrochiHxFullVectoringRobotModel>(robot_model_) != nullptr);
  ROS_INFO("[OrochiHxNavigator] %s mode", full_vectoring_mode_ ? "full vectoring" : "default");

  joint_control_pub_ = nh_.advertise<sensor_msgs::JointState>("joints_ctrl", 1);
  if (full_vectoring_mode_)
  {
    joint_roll_control_pub_ = nh_.advertise<sensor_msgs::JointState>("joint_roll_ctrl", 1);
    target_baselink_rpy_pub_ = nh_.advertise<geometry_msgs::Vector3Stamped>("final_target_baselink_rpy", 1);
  }
}

void OrochiHxNavigator::update()
{
  BaseNavigator::update();

  landingProcess();
  servoTorqueProcess();
}

void OrochiHxNavigator::servoTorqueProcess()
{
  const uint8_t state = getNaviState();

  if (!servo_torque_)
  {
    /* arming: ARM_ON_STATE is short (until takeoff), so also check the inflight states */
    if (state == ARM_ON_STATE || isInflightState())
    {
      if (setServoTorque(true))
      {
        servo_torque_ = true;
        ROS_INFO("[OrochiHxNavigator] enable the servo torque");
      }
    }
  }
  else
  {
    /* land / halt: STOP_STATE -> (ack from spinal) -> ARM_OFF_STATE.
       not in STOP_STATE, since the controller still sends gimbals_ctrl there and spinal enables the torque again */
    if (state == ARM_OFF_STATE)
    {
      if (setServoTorque(false))
      {
        servo_torque_ = false;
        ROS_INFO("[OrochiHxNavigator] disable the servo torque");
      }
    }
  }
}

bool OrochiHxNavigator::setServoTorque(bool enable)
{
  std_srvs::SetBool srv;
  srv.request.data = enable;

  bool ok = true;
  if (!joints_torque_client_.call(srv))
  {
    ROS_ERROR_THROTTLE(1.0, "[OrochiHxNavigator] failed to call service %s", joints_torque_control_srv_name_.c_str());
    ok = false;
  }
  if (!gimbals_torque_client_.call(srv))
  {
    ROS_ERROR_THROTTLE(1.0, "[OrochiHxNavigator] failed to call service %s", gimbals_torque_control_srv_name_.c_str());
    ok = false;
  }
  return ok;  // retry in the next loop if failed
}

void OrochiHxNavigator::landingProcess()
{
  /* receive the land command: hover at the current height, and make the robot level */
  if (getNaviState() == LAND_STATE && !level_flag_)
  {
    level_shape_msg_ = sensor_msgs::JointState();
    level_joint_roll_msg_ = sensor_msgs::JointState();

    const auto joint_state = robot_model_->kdlJointToMsg(robot_model_->getJointPositions());
    if (full_vectoring_mode_)
    {
      /* joint_roll{i} = 0, the distribution to male_roll{i} and female_roll{i} is done by the controller */
      for (int i = 1;; i++)
      {
        const auto& names = joint_state.name;
        if (std::find(names.begin(), names.end(), MALE_ROLL_PREFIX + std::to_string(i)) == names.end() ||
            std::find(names.begin(), names.end(), FEMALE_ROLL_PREFIX + std::to_string(i)) == names.end())
          break;
        level_joint_roll_msg_.name.push_back(JOINT_ROLL_PREFIX + std::to_string(i));
        level_joint_roll_msg_.position.push_back(0);
      }
    }
    else
    {
      /* male_roll{i} = female_roll{i} = 0, the yaw joints keep the current angles */
      for (const auto& name : joint_state.name)
      {
        if (startsWith(name, MALE_ROLL_PREFIX) || startsWith(name, FEMALE_ROLL_PREFIX))
        {
          level_shape_msg_.name.push_back(name);
          level_shape_msg_.position.push_back(0);
        }
      }
    }

    setNaviState(PRE_LAND_STATE);
    setTeleopFlag(false);
    setTargetPosZ(estimator_->getState(State::Z_COG, estimate_mode_)[0]);
    setTargetVelZ(0);
    land_height_ = 0;  // reset the land height, since it is updated in the first land_state. Thus, it is possible to
                       // have the same land height just after switching back to land state and thus stop in midair
    level_cmd_stamp_ = 0;  // send the level command immediately
    level_flag_ = true;
    ROS_INFO("[OrochiHxNavigator] shift to pre_land state to make the robot level");
  }

  /* wait until the robot becomes level, then back to the landing process */
  if (getNaviState() == PRE_LAND_STATE)
  {
    /* send the level command periodically to address lost package problem */
    if (ros::Time::now().toSec() - level_cmd_stamp_ > level_cmd_interval_)
    {
      sendLevelCommand();
      level_cmd_stamp_ = ros::Time::now().toSec();
    }

    if (isLevel())
    {
      ROS_INFO("[OrochiHxNavigator] back to land state");
      setNaviState(LAND_STATE);
      setTeleopFlag(true);
    }
  }
}

void OrochiHxNavigator::sendLevelCommand()
{
  if (full_vectoring_mode_)
  {
    level_joint_roll_msg_.header.stamp = ros::Time::now();
    joint_roll_control_pub_.publish(level_joint_roll_msg_);

    geometry_msgs::Vector3Stamped rpy_msg;
    rpy_msg.header.stamp = ros::Time::now();
    rpy_msg.vector.x = 0;
    rpy_msg.vector.y = 0;
    rpy_msg.vector.z = 0;
    target_baselink_rpy_pub_.publish(rpy_msg);
  }
  else
  {
    level_shape_msg_.header.stamp = ros::Time::now();
    joint_control_pub_.publish(level_shape_msg_);
  }
  ROS_INFO("[OrochiHxNavigator] send level pose command");
}

bool OrochiHxNavigator::isLevel()
{
  /* roll joints */
  const auto joint_state = robot_model_->kdlJointToMsg(robot_model_->getJointPositions());
  std::map<std::string, double> joints;
  for (size_t i = 0; i < joint_state.name.size(); i++)
    joints[joint_state.name.at(i)] = joint_state.position.at(i);

  if (full_vectoring_mode_)
  {
    for (int i = 1;; i++)
    {
      auto male = joints.find(MALE_ROLL_PREFIX + std::to_string(i));
      auto female = joints.find(FEMALE_ROLL_PREFIX + std::to_string(i));
      if (male == joints.end() || female == joints.end())
        break;
      if (fabs(male->second + female->second) > level_joint_thresh_)
        return false;
    }
  }
  else
  {
    for (const auto& joint : joints)
    {
      if ((startsWith(joint.first, MALE_ROLL_PREFIX) || startsWith(joint.first, FEMALE_ROLL_PREFIX)) &&
          fabs(joint.second) > level_joint_thresh_)
        return false;
    }
  }

  /* baselink: the CoG desire orientation is gradually changed by OrochiHxFullVectoringController, and it is always
     identity in the default mode */
  double r, p, y;
  robot_model_->getCogDesireOrientation<KDL::Rotation>().GetRPY(r, p, y);
  if (fabs(r) > level_baselink_thresh_ || fabs(p) > level_baselink_thresh_)
    return false;

  return true;
}

bool OrochiHxNavigator::isInflightState()
{
  return BaseNavigator::isInflightState() || getNaviState() == PRE_LAND_STATE;
}

void OrochiHxNavigator::reset()
{
  BaseNavigator::reset();

  level_flag_ = false;
  level_cmd_stamp_ = 0;
}

void OrochiHxNavigator::rosParamInit()
{
  BaseNavigator::rosParamInit();

  ros::NodeHandle navi_nh(nh_, "navigation");
  getParam<double>(navi_nh, "level_joint_thresh", level_joint_thresh_, 0.085);
  getParam<double>(navi_nh, "level_baselink_thresh", level_baselink_thresh_, 0.01);
  getParam<double>(navi_nh, "level_cmd_interval", level_cmd_interval_, 2.0);
  getParam<std::string>(navi_nh, "joints_torque_control_srv_name", joints_torque_control_srv_name_,
                        std::string("joints/torque_enable"));
  getParam<std::string>(navi_nh, "gimbals_torque_control_srv_name", gimbals_torque_control_srv_name_,
                        std::string("gimbals/torque_enable"));
}

/* plugin registration */
#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(aerial_robot_navigation::OrochiHxNavigator, aerial_robot_navigation::BaseNavigator);
