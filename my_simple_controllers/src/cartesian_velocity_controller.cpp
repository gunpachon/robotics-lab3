#include<my_simple_controllers/cartesian_velocity_controller.h>
#include <pluginlib/class_list_macros.hpp>  // to allow the controller to be loaded as a plugin
#include <controller_interface/controller_interface_base.hpp>
#include "controller_interface/helpers.hpp"

#include <kdl_parser/kdl_parser.hpp>
#include <kdl/frames.hpp>
#include <algorithm>

#include<chrono>
using namespace std::chrono_literals;

namespace my_simple_controllers {

//=====================================================================================
controller_interface::CallbackReturn CartesianVelocityController::on_init() {
  RCLCPP_INFO(get_node()->get_logger(), "Cartesian velocity controller initializing");

  try
  {
    // Create the parameter listener and get the parameters
    param_listener_ = std::make_shared<cartesian_velocity_controller::ParamListener>(get_node());
    params_ = param_listener_->get_params();
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }

  //here read robot description from parameter server
  if(!getRobotDescriptionFromServer())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Could not fetch robot_description from server");
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

bool CartesianVelocityController::getRobotDescriptionFromServer() {
  auto param_client = std::make_shared<rclcpp::SyncParametersClient>(get_node(), "/robot_state_publisher");
  while (!param_client->wait_for_service(1s))
  {
    if (!rclcpp::ok())
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Interrupted while waiting for the service. Exiting.");
      return false;
    }
    RCLCPP_INFO(get_node()->get_logger(), "Service not available, waiting again...");
  }

  auto parameters = param_client->get_parameters({ "robot_description" });
  for (auto& parameter : parameters)
  {
    if (parameter.get_name() == "robot_description")
    {
      urdf_ = parameter.value_to_string();
      break;
    }
  }
  return !urdf_.empty();
}

//called during configuration of command interfaces
controller_interface::InterfaceConfiguration CartesianVelocityController::command_interface_configuration() const
{
  // we command the velocity of every joint: "<joint>/velocity"
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  conf.names.reserve(joint_names_.size());
  for (const auto & joint : joint_names_) {
    conf.names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  return conf;
}

//called during configuration of state interfaces
controller_interface::InterfaceConfiguration CartesianVelocityController::state_interface_configuration() const
{
  // we read position (q) and velocity (q_dot) of every joint
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  conf.names.reserve(2 * joint_names_.size());
  for (const auto & joint : joint_names_) {
    conf.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
    conf.names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  return conf;
}

//configure parameters
controller_interface::CallbackReturn CartesianVelocityController::on_configure(
    const rclcpp_lifecycle::State & previous_state) {

  (void) previous_state; //clears warning
  const auto logger = get_node()->get_logger();
  RCLCPP_INFO(logger, "Cartesian velocity controller configuring");

  if (!param_listener_)
  {
    RCLCPP_ERROR(logger, "Error encountered during init");
    return controller_interface::CallbackReturn::ERROR;
  }

  // update the dynamic map parameters
  param_listener_->refresh_dynamic_parameters();

  // get parameters from the listener in case they were updated
  params_ = param_listener_->get_params();

  if (params_.joints.empty())
  {
    RCLCPP_ERROR(logger, "'joints' parameter is empty.");
    return CallbackReturn::FAILURE;
  }
  joint_names_ = params_.joints;
  n_joints_ = joint_names_.size();

  // ---- proportional gains: one for each DOF of the end effector ----
  if (params_.kp.size() != 6)
  {
    RCLCPP_ERROR(logger, "'kp' needs exactly 6 values, got %zu.", params_.kp.size());
    return CallbackReturn::FAILURE;
  }
  for (size_t i = 0; i < 6; ++i) {
    kp_(i) = params_.kp[i];
  }

  // ---- parse urdf string into a KDL tree, then extract the chain ----
  base_frame_ = params_.base_frame;
  tip_frame_  = params_.tip_frame;

  KDL::Tree tree;
  if (!kdl_parser::treeFromString(urdf_, tree)) {
    RCLCPP_ERROR(logger, "Failed to parse URDF into a KDL tree");
    return CallbackReturn::ERROR;
  }
  if (!tree.getChain(base_frame_, tip_frame_, chain_)) {
    RCLCPP_ERROR(logger, "Failed to get KDL chain from %s to %s",
                 base_frame_.c_str(), tip_frame_.c_str());
    return CallbackReturn::ERROR;
  }
  if (chain_.getNrOfJoints() != n_joints_) {
    RCLCPP_ERROR(logger, "KDL chain %s -> %s has %u joints, but 'joints' has %u",
                 base_frame_.c_str(), tip_frame_.c_str(), chain_.getNrOfJoints(), n_joints_);
    return CallbackReturn::ERROR;
  }

  // KDL orders joints along the chain; our interfaces are ordered like the
  // 'joints' parameter. Build a map so each value goes to the right joint.
  chain_to_param_.clear();
  for (const auto & seg : chain_.segments) {
    if (seg.getJoint().getType() == KDL::Joint::None) continue;  // skip fixed joints
    auto it = std::find(joint_names_.begin(), joint_names_.end(), seg.getJoint().getName());
    if (it == joint_names_.end()) {
      RCLCPP_ERROR(logger, "Chain joint %s is not in the 'joints' parameter",
                   seg.getJoint().getName().c_str());
      return CallbackReturn::ERROR;
    }
    chain_to_param_.push_back(std::distance(joint_names_.begin(), it));
  }

  fk_solver_  = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
  jac_solver_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);

  // allocate everything here so that update() does not allocate memory
  q_.resize(n_joints_);
  qdot_.resize(n_joints_);
  jac_.resize(n_joints_);
  qdot_cmd_ = Eigen::VectorXd::Zero(n_joints_);

  // ---- Cartesian velocity command topic; the initial command is zero velocity ----
  command_buffer_.writeFromNonRT(KDL::Twist::Zero());
  command_sub_ = get_node()->create_subscription<geometry_msgs::msg::Twist>(
    "~/cmd_vel", rclcpp::SystemDefaultsQoS(),
    [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
      command_buffer_.writeFromNonRT(KDL::Twist(
        KDL::Vector(msg->linear.x, msg->linear.y, msg->linear.z),
        KDL::Vector(msg->angular.x, msg->angular.y, msg->angular.z)));
    });

  RCLCPP_INFO(logger, "KDL chain %s -> %s has %u joints, integrate_q is %s",
              base_frame_.c_str(), tip_frame_.c_str(), chain_.getNrOfJoints(),
              params_.integrate_q ? "on" : "off");
  RCLCPP_INFO(logger, "Cartesian velocity controller configured");
  return CallbackReturn::SUCCESS;
}

//clears state and will start control after this
controller_interface::CallbackReturn CartesianVelocityController::on_activate(
    const rclcpp_lifecycle::State & previous_state) {

  (void)previous_state;
  const auto logger = get_node()->get_logger();
  RCLCPP_INFO(logger, "Cartesian velocity controller activating");

  //order all interfaces like joint_names_
  position_state_.clear();
  velocity_state_.clear();
  velocity_command_.clear();
  if (!controller_interface::get_ordered_interfaces(
        state_interfaces_, joint_names_, hardware_interface::HW_IF_POSITION, position_state_) ||
      !controller_interface::get_ordered_interfaces(
        state_interfaces_, joint_names_, hardware_interface::HW_IF_VELOCITY, velocity_state_) ||
      !controller_interface::get_ordered_interfaces(
        command_interfaces_, joint_names_, hardware_interface::HW_IF_VELOCITY, velocity_command_))
  {
    RCLCPP_ERROR(logger, "Expected %u position/velocity state and velocity command interfaces",
                 n_joints_);
    return CallbackReturn::ERROR;
  }

  // read the starting configuration; p_d(0) is the pose we start in (from FK)
  for (size_t k = 0; k < chain_to_param_.size(); ++k) {
    q_(k) = position_state_[chain_to_param_[k]].get().get_value();
  }
  if (fk_solver_->JntToCart(q_, x_des_) < 0) {
    RCLCPP_ERROR(logger, "FK solver failed for the starting configuration");
    return CallbackReturn::ERROR;
  }

  // always start from zero commanded velocity
  command_buffer_.writeFromNonRT(KDL::Twist::Zero());
  commandZeroVelocity();

  RCLCPP_INFO(logger, "Cartesian velocity controller activated");
  return CallbackReturn::SUCCESS;
}

//clean-up back to a state from which we can start the controller
controller_interface::CallbackReturn CartesianVelocityController::on_deactivate(
    const rclcpp_lifecycle::State & previous_state) {

  (void)previous_state;
  RCLCPP_INFO(get_node()->get_logger(), "Cartesian velocity controller deactivating");
  commandZeroVelocity();
  return CallbackReturn::SUCCESS;
}

void CartesianVelocityController::commandZeroVelocity() {
  for (auto & command : velocity_command_) {
    command.get().set_value(0.0);
  }
}

//called once every cycle to update --> use realtime tools within this
controller_interface::return_type CartesianVelocityController::update(
    const rclcpp::Time & time, const rclcpp::Duration & period) {

  (void)time;
  const double dt = period.seconds();

  // ---- read q and q_dot from the state interfaces ----
  // with integrate_q we keep our own q (integrated below) and do not read it
  for (size_t k = 0; k < chain_to_param_.size(); ++k) {
    if (!params_.integrate_q) {
      q_(k) = position_state_[chain_to_param_[k]].get().get_value();
    }
    qdot_(k) = velocity_state_[chain_to_param_[k]].get().get_value();
  }

  // ---- forward kinematics FK(q) and Jacobian J(q) of the end effector ----
  KDL::Frame x;
  if (fk_solver_->JntToCart(q_, x) < 0 || jac_solver_->JntToJac(q_, jac_) < 0) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                         "FK or Jacobian solver failed, commanding zero velocity");
    commandZeroVelocity();
    return controller_interface::return_type::OK;
  }

  // ---- desired pose: p_d(i) = p_d(i-1) + p_d_dot * dt ----
  // addDelta moves the position along the linear part and rotates about the angular part
  const KDL::Twist xd_dot = *command_buffer_.readFromRT();
  x_des_ = KDL::addDelta(x_des_, xd_dot, dt);

  // ---- pose error e = p_d - FK(q), as a 6D vector (position, then rotation vector) ----
  const KDL::Twist e = KDL::diff(x, x_des_);

  // ---- desired control u = Kp e + p_d_dot ----
  Eigen::Matrix<double, 6, 1> u;
  for (int i = 0; i < 6; ++i) {
    u(i) = kp_(i) * e(i) + xd_dot(i);
  }

  // ---- joint control q_dot = J^-1(q) u ----
  // J is 6 x n and not square (n = 7 for the panda), so we use the damped
  // pseudo-inverse: q_dot = J^T (J J^T + lambda^2 I)^-1 u
  const auto & J = jac_.data;
  Eigen::Matrix<double, 6, 6> JJt = J * J.transpose();
  JJt.diagonal().array() += params_.damping * params_.damping;
  const Eigen::Matrix<double, 6, 1> y = JJt.ldlt().solve(u);
  qdot_cmd_.noalias() = J.transpose() * y;

  // ---- set the desired velocity to the joint command interfaces ----
  for (size_t k = 0; k < chain_to_param_.size(); ++k) {
    velocity_command_[chain_to_param_[k]].get().set_value(qdot_cmd_(k));
    if (params_.integrate_q) {
      q_(k) += qdot_cmd_(k) * dt;  // numerical integration of q
    }
  }
  return controller_interface::return_type::OK;
}


}

// make the controller available to the library loader
PLUGINLIB_EXPORT_CLASS(my_simple_controllers::CartesianVelocityController,
    controller_interface::ControllerInterface)
