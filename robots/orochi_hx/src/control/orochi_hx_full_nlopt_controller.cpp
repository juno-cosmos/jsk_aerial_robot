#include <orochi_hx/control/orochi_hx_full_nlopt_controller.h>
#include <angles/angles.h>
#include <chrono>

using namespace aerial_robot_model;
using namespace aerial_robot_control;

namespace
{
double pitchAllocationCostFunc(const std::vector<double>& x, std::vector<double>& grad, void* ptr)
{
  return reinterpret_cast<OrochiHxFullNloptController*>(ptr)->pitchAllocationCost(x, grad);
}
}  // namespace

OrochiHxFullNloptController::OrochiHxFullNloptController()
  : OrochiHxFullVectoringController()
  , pitch_alloc_initialized_(false)
  , nlopt_result_(0)
  , nlopt_iterations_(0)
  , nlopt_solve_time_(0.0)
{
}

void OrochiHxFullNloptController::initialize(ros::NodeHandle nh, ros::NodeHandle nhp,
                                             boost::shared_ptr<aerial_robot_model::RobotModel> robot_model,
                                             boost::shared_ptr<aerial_robot_estimation::StateEstimator> estimator,
                                             boost::shared_ptr<aerial_robot_navigation::BaseNavigator> navigator,
                                             double ctrl_loop_rate)
{
  OrochiHxFullVectoringController::initialize(nh, nhp, robot_model, estimator, navigator, ctrl_loop_rate);

  rotor_tilt_.resize(motor_num_, 0.0);
  planned_gimbal_roll_.resize(motor_num_, 0.0);
  pitch_alloc_x_.resize(2 * motor_num_, 0.0);
  pa_wrench_map_.resize(motor_num_, Eigen::MatrixXd::Zero(6, 3));
  pa_body_rot_.resize(motor_num_, Eigen::Matrix3d::Identity());
  pa_target_wrench_ = Eigen::VectorXd::Zero(6);
  wrench_error_ = Eigen::VectorXd::Zero(6);

  nloptParamInit();

  planned_gimbal_roll_pub_ = nh_.advertise<std_msgs::Float32MultiArray>("debug/planned_gimbal_roll", 1);
  nlopt_result_pub_ = nh_.advertise<std_msgs::Int16>("debug/nlopt_result", 1);
  nlopt_iterations_pub_ = nh_.advertise<std_msgs::Int16>("debug/nlopt_iterations", 1);
  nlopt_solve_time_pub_ = nh_.advertise<std_msgs::Float32>("debug/nlopt_solve_time", 1);
  wrench_error_pub_ = nh_.advertise<std_msgs::Float32MultiArray>("debug/wrench_error", 1);
}

void OrochiHxFullNloptController::nloptParamInit()
{
  ros::NodeHandle control_nh(nh_, "controller");

  getParam<double>(control_nh, "pitch_alloc_thrust_weight", pitch_alloc_thrust_weight_, 1e-4);
  getParam<int>(control_nh, "nlopt_maxeval", nlopt_maxeval_, 200);

  pitch_alloc_wrench_weight_ = { 1.0, 1.0, 1.0, 10.0, 10.0, 10.0 };
  std::vector<double> w;
  if (control_nh.getParam("pitch_alloc_wrench_weight", w))
  {
    if (w.size() == 6)
      pitch_alloc_wrench_weight_ = w;
    else
      ROS_ERROR("[OrochiHxFullNloptController] the size of pitch_alloc_wrench_weight should be 6, use default");
  }

  /* tilt angle of each thruster (pitch of rotor{i} joint in urdf), same as OrochiHxController */
  auto urdf_model = robot_model_->getUrdfModel();
  for (int i = 0; i < motor_num_; i++)
  {
    std::string rotor_joint_name = std::string("rotor") + std::to_string(i + 1);
    urdf::JointConstSharedPtr joint = urdf_model.getJoint(rotor_joint_name);
    if (!joint)
      throw std::runtime_error("[OrochiHxFullNloptController] joint not found in urdf: " + rotor_joint_name);
    double r, p, y;
    joint->parent_to_joint_origin_transform.rotation.getRPY(r, p, y);
    rotor_tilt_.at(i) = p;
  }
}

void OrochiHxFullNloptController::reset()
{
  OrochiHxFullVectoringController::reset();

  std::fill(planned_gimbal_roll_.begin(), planned_gimbal_roll_.end(), 0.0);
  pitch_alloc_initialized_ = false;
}

void OrochiHxFullNloptController::activate()
{
  OrochiHxFullVectoringController::activate();

  std::fill(planned_gimbal_roll_.begin(), planned_gimbal_roll_.end(), 0.0);
  pitch_alloc_initialized_ = false;
}

void OrochiHxFullNloptController::fullVectoringAllocation()
{
  /* 1. gimbal roll: allocation of the gravity compensation by Q(phi_j, psi_j) (every control loop, no filter) */
  if (start_rp_integration_)
    planGimbalRoll();
  else  // before takeoff (and during force landing), keep the gimbals neutral
    std::fill(planned_gimbal_roll_.begin(), planned_gimbal_roll_.end(), 0.0);

  /* 2. thrust and gimbal pitch with the measured gimbal roll */
  preparePitchAllocation();
  if (!pitch_alloc_initialized_)
  {
    linearPitchAllocation();
    pitch_alloc_initialized_ = true;
  }
  else if (!nonlinearPitchAllocation())
  {
    ROS_WARN_THROTTLE(1.0, "[OrochiHxFullNloptController] nlopt failed (result: %d), use linear allocation result",
                      nlopt_result_);
    linearPitchAllocation();
  }

  /* 3. set the targets */
  Eigen::VectorXd exerted_wrench = Eigen::VectorXd::Zero(6);
  for (int i = 0; i < motor_num_; i++)
  {
    double lambda = std::clamp(pitch_alloc_x_.at(i), robot_model_->getThrustLowerLimit(),
                               robot_model_->getThrustUpperLimit());
    double th = pitch_alloc_x_.at(i + motor_num_);
    target_base_thrust_.at(i) = lambda;
    target_gimbal_roll_.at(i) = planned_gimbal_roll_.at(i);
    target_gimbal_pitch_.at(i) = start_rp_integration_ ? th : 0.0;

    /* debug: thrust force expressed in female{i} (same as OrochiHxFullVectoringController) */
    Eigen::Vector3d u(sin(th + rotor_tilt_.at(i)), 0, cos(th + rotor_tilt_.at(i)));
    double phi_f = robot_model_for_control_->getCurrentGimbalRollAngles().at(i);
    target_vectoring_f_.segment(3 * i, 3) = Eigen::AngleAxisd(-phi_f, Eigen::Vector3d::UnitX()) * (lambda * u);
    exerted_wrench += pa_wrench_map_.at(i) * pa_body_rot_.at(i) * (lambda * u);
  }
  wrench_error_ = exerted_wrench - pa_target_wrench_;
}

void OrochiHxFullNloptController::planGimbalRoll()
{
  /* allocation matrix Q(phi_j, psi_j): wrench = Q * [f_1; ...; f_N], f_i is expressed in female{i} */
  std::vector<Eigen::Matrix3d> links_rotation_from_cog =
      robot_model_for_control_->getLinksRotationFromCog<Eigen::Matrix3d>();
  std::vector<Eigen::Vector3d> rotors_origin_from_cog =
      robot_model_for_control_->getRotorsOriginFromCog<Eigen::Vector3d>();
  const double m_f_rate = robot_model_for_control_->getMFRate();
  const std::map<int, int> rotor_direction = robot_model_for_control_->getRotorDirection();

  Eigen::MatrixXd full_q_mat = Eigen::MatrixXd::Zero(6, 3 * motor_num_);
  Eigen::MatrixXd wrench_map = Eigen::MatrixXd::Zero(6, 3);
  wrench_map.topRows(3) = Eigen::Matrix3d::Identity();
  for (int i = 0; i < motor_num_; i++)
  {
    wrench_map.bottomRows(3) = aerial_robot_model::skew(rotors_origin_from_cog.at(i)) +
                               m_f_rate * rotor_direction.at(i + 1) * Eigen::Matrix3d::Identity();
    full_q_mat.middleCols(3 * i, 3) = wrench_map * links_rotation_from_cog.at(i);
  }

  /* wrench to compensate the gravity (the CoG frame is kept level by the controller) */
  Eigen::VectorXd gravity_wrench = Eigen::VectorXd::Zero(6);
  gravity_wrench.head(3) = robot_model_for_control_->getMass() * robot_model_for_control_->getGravity3d();

  Eigen::VectorXd f = aerial_robot_model::pseudoinverse(full_q_mat) * gravity_wrench;
  for (int i = 0; i < motor_num_; i++)
  {
    Eigen::Vector3d f_i = f.segment(3 * i, 3);
    planned_gimbal_roll_.at(i) = atan2(f_i.y(), f_i.z());
  }
}

void OrochiHxFullNloptController::preparePitchAllocation()
{
  std::vector<Eigen::Matrix3d> links_rotation_from_cog =
      robot_model_for_control_->getLinksRotationFromCog<Eigen::Matrix3d>();
  std::vector<Eigen::Vector3d> rotors_origin_from_cog =
      robot_model_for_control_->getRotorsOriginFromCog<Eigen::Vector3d>();
  std::vector<double> gimbal_roll = robot_model_for_control_->getCurrentGimbalRollAngles();  // measured phi^f
  const double m_f_rate = robot_model_for_control_->getMFRate();
  const std::map<int, int> rotor_direction = robot_model_for_control_->getRotorDirection();

  for (int i = 0; i < motor_num_; i++)
  {
    /* female_roll: parent body{i}, child female{i}, axis x => R_cog_body = R_cog_female * Rx(-phi^f) */
    pa_body_rot_.at(i) =
        links_rotation_from_cog.at(i) * Eigen::AngleAxisd(-gimbal_roll.at(i), Eigen::Vector3d::UnitX()).toRotationMatrix();
    pa_wrench_map_.at(i).topRows(3) = Eigen::Matrix3d::Identity();
    pa_wrench_map_.at(i).bottomRows(3) = aerial_robot_model::skew(rotors_origin_from_cog.at(i)) +
                                         m_f_rate * rotor_direction.at(i + 1) * Eigen::Matrix3d::Identity();
  }

  pa_target_wrench_.head(3) = robot_model_for_control_->getMass() * target_acc_cog_.head(3);
  pa_target_wrench_.tail(3) = robot_model_for_control_->getInertia<Eigen::Matrix3d>() * target_acc_cog_.tail(3);
}

double OrochiHxFullNloptController::pitchAllocationCost(const std::vector<double>& x, std::vector<double>& grad)
{
  // x = [lambda_1 .. lambda_N, th_1 .. th_N]
  // cost = r^T W r + eps * sum(lambda_i^2),  r = sum_i lambda_i * q_i(th_i) - w
  nlopt_iterations_++;

  std::vector<Eigen::VectorXd> q(motor_num_), dq(motor_num_);
  Eigen::VectorXd r = -pa_target_wrench_;
  for (int i = 0; i < motor_num_; i++)
  {
    double a = x.at(i + motor_num_) + rotor_tilt_.at(i);
    Eigen::Matrix<double, 6, 3> m = pa_wrench_map_.at(i) * pa_body_rot_.at(i);
    q.at(i) = m * Eigen::Vector3d(sin(a), 0, cos(a));
    dq.at(i) = m * Eigen::Vector3d(cos(a), 0, -sin(a));
    r += x.at(i) * q.at(i);
  }

  Eigen::VectorXd W = Eigen::Map<const Eigen::VectorXd>(pitch_alloc_wrench_weight_.data(), 6);
  Eigen::VectorXd Wr = W.cwiseProduct(r);

  double cost = r.dot(Wr);
  for (int i = 0; i < motor_num_; i++)
    cost += pitch_alloc_thrust_weight_ * x.at(i) * x.at(i);

  if (!grad.empty())
  {
    for (int i = 0; i < motor_num_; i++)
    {
      grad.at(i) = 2 * q.at(i).dot(Wr) + 2 * pitch_alloc_thrust_weight_ * x.at(i);
      grad.at(i + motor_num_) = 2 * x.at(i) * dq.at(i).dot(Wr);
    }
  }
  return cost;
}

bool OrochiHxFullNloptController::nonlinearPitchAllocation()
{
  const int n = 2 * motor_num_;
  nlopt_iterations_ = 0;

  nlopt::opt solver(nlopt::LD_SLSQP, n);
  solver.set_min_objective(pitchAllocationCostFunc, this);

  std::vector<double> lb(n), ub(n);
  for (int i = 0; i < motor_num_; i++)
  {
    lb.at(i) = robot_model_->getThrustLowerLimit();
    ub.at(i) = robot_model_->getThrustUpperLimit();
    lb.at(i + motor_num_) = -M_PI;
    ub.at(i + motor_num_) = M_PI;
  }
  solver.set_lower_bounds(lb);
  solver.set_upper_bounds(ub);
  solver.set_xtol_rel(1e-6);
  solver.set_ftol_rel(1e-8);
  solver.set_maxeval(nlopt_maxeval_);

  /* warm start from the previous solution */
  std::vector<double> x = pitch_alloc_x_;
  for (int i = 0; i < motor_num_; i++)
    x.at(i + motor_num_) = angles::normalize_angle(x.at(i + motor_num_));
  for (int i = 0; i < n; i++)
    x.at(i) = std::clamp(x.at(i), lb.at(i), ub.at(i));

  double min_cost;
  const auto solve_start = std::chrono::steady_clock::now();
  try
  {
    nlopt_result_ = solver.optimize(x, min_cost);
  }
  catch (const std::exception& e)
  {
    nlopt_result_ = nlopt::FAILURE;
  }
  nlopt_solve_time_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - solve_start).count();

  if (nlopt_result_ < nlopt::SUCCESS || nlopt_result_ >= nlopt::MAXEVAL_REACHED)
    return false;

  pitch_alloc_x_ = x;
  return true;
}

void OrochiHxFullNloptController::linearPitchAllocation()
{
  /* wrench = A * [fx_1, fz_1, ..., fx_N, fz_N], (fx_i, fz_i) is the thrust force in the x-z plane of body{i} */
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(6, 2 * motor_num_);
  for (int i = 0; i < motor_num_; i++)
  {
    Eigen::MatrixXd m = pa_wrench_map_.at(i) * pa_body_rot_.at(i);
    A.col(2 * i) = m.col(0);
    A.col(2 * i + 1) = m.col(2);
  }

  Eigen::VectorXd y = aerial_robot_model::pseudoinverse(A) * pa_target_wrench_;
  for (int i = 0; i < motor_num_; i++)
  {
    pitch_alloc_x_.at(i) = y.segment(2 * i, 2).norm();
    pitch_alloc_x_.at(i + motor_num_) = angles::normalize_angle(atan2(y(2 * i), y(2 * i + 1)) - rotor_tilt_.at(i));
  }
}

void OrochiHxFullNloptController::sendCmd()
{
  OrochiHxFullVectoringController::sendCmd();

  std_msgs::Float32MultiArray planned_msg, wrench_error_msg;
  planned_msg.data.assign(planned_gimbal_roll_.begin(), planned_gimbal_roll_.end());
  for (int i = 0; i < wrench_error_.size(); i++)
    wrench_error_msg.data.push_back(wrench_error_(i));
  planned_gimbal_roll_pub_.publish(planned_msg);
  wrench_error_pub_.publish(wrench_error_msg);

  std_msgs::Int16 result_msg, iterations_msg;
  result_msg.data = nlopt_result_;
  iterations_msg.data = nlopt_iterations_;
  nlopt_result_pub_.publish(result_msg);
  nlopt_iterations_pub_.publish(iterations_msg);

  std_msgs::Float32 solve_time_msg;
  solve_time_msg.data = nlopt_solve_time_;
  nlopt_solve_time_pub_.publish(solve_time_msg);
}

/* plugin registration */
#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(aerial_robot_control::OrochiHxFullNloptController, aerial_robot_control::ControlBase);
