// -*- mode: c++ -*-

#pragma once

#include <orochi_hx/control/orochi_hx_full_vectoring_controller.h>
#include <nlopt.hpp>
#include <std_msgs/Float32.h>
#include <std_msgs/Int16.h>

namespace aerial_robot_control
{
/*
  Full nlopt controller of orochi_hx (full_nlopt_202612 mode)

  Same as OrochiHxFullVectoringController except for the allocation, which consists of two layers:

  1. gimbal roll (every control loop):
       the wrench to compensate the gravity (no feedback term) is allocated to the 3D thrust force of each rotor
       (expressed in female{i}) by the pseudo inverse of Q(phi_j, psi_j), and the gimbal roll phi_g is extracted,
       which is sent to female_roll{i} = phi_g and male_roll{i} = phi_j - phi_g.
  2. pitch only allocation (every control loop):
       with the measured gimbal roll fixed, the target wrench (feedback of PID) is realized by the thrust lambda_i and
       the gimbal pitch th_g, solving
         min_{lambda, th_g} || Q(th_g) lambda - w ||^2_W + eps || lambda ||^2   (nlopt, LD_SLSQP, bounds only)
       where the thrust direction expressed in body{i} is Ry(th_g + rotor_tilt) * e_z, and
       R_cog_body = R_cog_female * Rx(-phi^f).
       if nlopt fails, the pseudo inverse solution of the 2N (body x, z) allocation is used.
*/
class OrochiHxFullNloptController : public OrochiHxFullVectoringController
{
public:
  OrochiHxFullNloptController();
  ~OrochiHxFullNloptController() = default;

  void initialize(ros::NodeHandle nh, ros::NodeHandle nhp,
                  boost::shared_ptr<aerial_robot_model::RobotModel> robot_model,
                  boost::shared_ptr<aerial_robot_estimation::StateEstimator> estimator,
                  boost::shared_ptr<aerial_robot_navigation::BaseNavigator> navigator, double ctrl_loop_rate) override;

  /* for nlopt callback */
  double pitchAllocationCost(const std::vector<double>& x, std::vector<double>& grad);

private:
  ros::Publisher planned_gimbal_roll_pub_;  // for debug
  ros::Publisher nlopt_result_pub_;         // for debug
  ros::Publisher nlopt_iterations_pub_;     // for debug
  ros::Publisher nlopt_solve_time_pub_;     // for debug
  ros::Publisher wrench_error_pub_;         // for debug

  /* parameters */
  double pitch_alloc_thrust_weight_;           // eps
  std::vector<double> pitch_alloc_wrench_weight_;  // diag(W), size 6
  int nlopt_maxeval_;

  /* state */
  std::vector<double> rotor_tilt_;
  std::vector<double> planned_gimbal_roll_;   // phi_g
  bool pitch_alloc_initialized_;
  std::vector<double> pitch_alloc_x_;  // [lambda_1..N, th_1..N], warm start
  int nlopt_result_;
  int nlopt_iterations_;
  double nlopt_solve_time_;  // [ms]
  Eigen::VectorXd wrench_error_;

  /* data for nlopt callback (updated every control loop) */
  std::vector<Eigen::MatrixXd> pa_wrench_map_;    // 6x3, [I; skew(p_i) + kappa_i I]
  std::vector<Eigen::Matrix3d> pa_body_rot_;      // R_cog_body
  Eigen::VectorXd pa_target_wrench_;

  void reset() override;
  void activate() override;
  void fullVectoringAllocation() override;
  void sendCmd() override;

  void nloptParamInit();
  void planGimbalRoll();
  void preparePitchAllocation();
  bool nonlinearPitchAllocation();
  void linearPitchAllocation();
};
};  // namespace aerial_robot_control
