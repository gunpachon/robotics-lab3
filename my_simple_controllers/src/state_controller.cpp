#include<my_simple_controllers/state_controller.h>
#include <pluginlib/class_list_macros.hpp>  // to allow the controller to be loaded as a plugin
#include <unistd.h>  // usleep()
#include <controller_interface/controller_interface_base.hpp>
#include "controller_interface/helpers.hpp"

#include <kdl_parser/kdl_parser.hpp>
#include <algorithm>

#include<chrono>
using namespace std::chrono_literals;

namespace my_simple_controllers {


////////////////////////////////////////////////////////////////////////////////
//  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -
// -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -
//-  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -  -
////////////////////////////////////////////////////////////////////////////////
//
//              R O S   C O N T R O L L E R   I N T E R F A C E
//
////////////////////////////////////////////////////////////////////////////////

//=====================================================================================
controller_interface::CallbackReturn StateController::on_init() {
  RCLCPP_INFO(get_node()->get_logger(), "State controller initializing");
  
  try
  {
    // Create the parameter listener and get the parameters
    param_listener_ = std::make_shared<ParamListener>(get_node());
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

  //read other parameters as required from config
  return CallbackReturn::SUCCESS;
}
        
bool StateController::getRobotDescriptionFromServer() {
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
  return true;
}

//called during configuration of command interfaces
controller_interface::InterfaceConfiguration StateController::command_interface_configuration() const
{
  //RCLCPP_INFO(get_node()->get_logger(), "State controller does not claim any command interfaces");
  
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::NONE;
  return conf;
}

//called during configuration of state interfaces
controller_interface::InterfaceConfiguration StateController::state_interface_configuration() const 
{
  //RCLCPP_INFO(get_node()->get_logger(), "State controller claiming state interfaces");
  
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::ALL;
  return conf; 
}

//configure parameters
controller_interface::CallbackReturn StateController::on_configure(
    const rclcpp_lifecycle::State & previous_state) {

  (void) previous_state; //clears warning 
  const auto logger = get_node()->get_logger();
  RCLCPP_INFO(get_node()->get_logger(), "State controller configuring");

  if (!param_listener_)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Error encountered during init");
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

  joint_names_ =  params_.joints;
  // get degrees of freedom
  n_joints_ = joint_names_.size();

  if (params_.state_interfaces.empty())
  {
    RCLCPP_ERROR(logger, "'state_interfaces' parameter is empty.");
    return CallbackReturn::FAILURE;
  }

  // Check if only allowed interface types are used and initialize storage to avoid memory
  // allocation during activation
  joint_state_interface_.resize(allowed_state_interface_types_.size());

  auto has_ifce_type = [](const std::vector<std::string> & interface_type_list, const std::string & interface_type) {
    return std::find(interface_type_list.begin(), interface_type_list.end(), interface_type) !=
         interface_type_list.end();
  };
  bool has_pos = has_ifce_type(params_.state_interfaces, hardware_interface::HW_IF_POSITION);
  bool has_vel = has_ifce_type(params_.state_interfaces, hardware_interface::HW_IF_VELOCITY);

  if(has_pos && has_vel) {
    RCLCPP_INFO(logger,"We have both position and velocity state info, all good.\n");
  } else {
    RCLCPP_ERROR(logger, "'state_interfaces' need to contain both position and velocity");
    return CallbackReturn::FAILURE;
  }
  
  auto get_interface_list = [](const std::vector<std::string> & interface_types)
  {
    std::stringstream ss_interfaces;
    for (size_t index = 0; index < interface_types.size(); ++index)
    {
      if (index != 0)
      {
        ss_interfaces << " ";
      }
      ss_interfaces << interface_types[index];
    }
    return ss_interfaces.str();
  };

  // Print output so users can be sure the interface setup is correct
  RCLCPP_INFO(
    logger, "State interfaces are [%s].",
    get_interface_list(params_.state_interfaces).c_str());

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
  fk_solver_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
  q_.resize(chain_.getNrOfJoints());

  // KDL orders joints along the chain; our interfaces are ordered like the
  // 'joints' parameter. Build a map so each angle goes to the right joint.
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
  RCLCPP_INFO(logger, "KDL chain %s -> %s has %u joints",
              base_frame_.c_str(), tip_frame_.c_str(), chain_.getNrOfJoints());

  // ---- initialize the (realtime) TF publisher ----
  tf_pub_ = get_node()->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::SystemDefaultsQoS());
  rt_tf_pub_ = std::make_unique<TfPublisher>(tf_pub_);
  rt_tf_pub_->lock();
  rt_tf_pub_->msg_.transforms.resize(1);
  rt_tf_pub_->msg_.transforms[0].header.frame_id = base_frame_;
  rt_tf_pub_->msg_.transforms[0].child_frame_id  = tip_frame_ + "_fk";
  rt_tf_pub_->unlock();
  elapsed_ = 0.0;

  RCLCPP_INFO(logger, "State controller configured");
  return CallbackReturn::SUCCESS;

}

//clears state and will start control after this
controller_interface::CallbackReturn StateController::on_activate(
    const rclcpp_lifecycle::State & previous_state) {

  (void)previous_state;
  const auto logger = get_node()->get_logger();
  RCLCPP_INFO(logger, "State controller activating");

  // update the dynamic map parameters
  param_listener_->refresh_dynamic_parameters();

  // get parameters from the listener in case they were updated
  params_ = param_listener_->get_params();

  //order all joints in storage
  for (const auto & interface : params_.state_interfaces)
  {
    auto it =
      std::find(allowed_state_interface_types_.begin(), allowed_state_interface_types_.end(), interface);
    auto index = std::distance(allowed_state_interface_types_.begin(), it);
    if (it==allowed_state_interface_types_.end()) {
      RCLCPP_ERROR(logger, "Could not find interface of type %s in allowed interfaces",interface.c_str());
      return CallbackReturn::ERROR;
    }
    if (!controller_interface::get_ordered_interfaces(
          state_interfaces_, joint_names_, interface, joint_state_interface_[index]))
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "Expected %u '%s' state interfaces, got %lu.", n_joints_,
        interface.c_str(), joint_state_interface_[index].size());
      return CallbackReturn::ERROR;
    } 
  }

  RCLCPP_INFO(logger, "State controller activated");
  return CallbackReturn::SUCCESS;
}

//clean-up back to a state from which we can start the controller
controller_interface::CallbackReturn StateController::on_deactivate(
    const rclcpp_lifecycle::State & previous_state) {

  (void)previous_state;
  RCLCPP_INFO(get_node()->get_logger(), "State controller deactivating");
  return CallbackReturn::SUCCESS;
}

//called once every cycle to update --> use realtime tools within this
controller_interface::return_type StateController::update(
    const rclcpp::Time & time, const rclcpp::Duration & period) {

  // ---- throttle: only compute and publish at state_publish_rate ----
  elapsed_ += period.seconds();
  if (elapsed_ < 1.0 / params_.state_publish_rate) {
    return controller_interface::return_type::OK;
  }
  elapsed_ = 0.0;

  // ---- read joint positions (slot 0 of allowed types = position) ----
  for (size_t k = 0; k < chain_to_param_.size(); ++k) {
    q_(k) = joint_state_interface_[0][chain_to_param_[k]].get().get_value();
  }

  // ---- forward kinematics ----
  KDL::Frame tip_pose;
  if (fk_solver_->JntToCart(q_, tip_pose) < 0) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                         "FK solver failed");
    return controller_interface::return_type::OK;
  }

  // ---- publish as TF: base_frame -> tip_frame_fk ----
  if (rt_tf_pub_ && rt_tf_pub_->trylock()) {
    auto & t = rt_tf_pub_->msg_.transforms[0];
    t.header.stamp = time;
    t.transform.translation.x = tip_pose.p.x();
    t.transform.translation.y = tip_pose.p.y();
    t.transform.translation.z = tip_pose.p.z();
    tip_pose.M.GetQuaternion(t.transform.rotation.x, t.transform.rotation.y,
                             t.transform.rotation.z, t.transform.rotation.w);
    rt_tf_pub_->unlockAndPublish();
  }
  return controller_interface::return_type::OK;
} 


}

// make the controller available to the library loader
PLUGINLIB_EXPORT_CLASS(my_simple_controllers::StateController,
    controller_interface::ControllerInterface)
