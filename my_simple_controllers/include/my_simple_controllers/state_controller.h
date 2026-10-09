#ifndef SIMPLE_STATE_CONTROLLER_H
#define SIMPLE_STATE_CONTROLLER_H

#include <rclcpp/rclcpp.hpp>
#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include <realtime_tools/realtime_publisher.h>
#include <tf2_msgs/msg/tf_message.hpp>

#include <kdl/chain.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>

#include <memory>

//auto-gernerated by generate_parameters library
#include "my_simple_controller_parameters.hpp"

namespace my_simple_controllers {

  class StateController : public controller_interface::ControllerInterface {
    public:
        //ROS2 control requires that we implement these functions:
        //called during configuration of command interfaces
        controller_interface::InterfaceConfiguration command_interface_configuration() const override;
        //called during configuration of state interfaces
        controller_interface::InterfaceConfiguration state_interface_configuration() const override;
        //calls init on base class
        controller_interface::CallbackReturn on_init() override;
        //configure parameters
        controller_interface::CallbackReturn on_configure(
            const rclcpp_lifecycle::State & previous_state) override;

        //clears state and will start control after this
        controller_interface::CallbackReturn on_activate(
            const rclcpp_lifecycle::State & previous_state) override;
        //clean-up back to a state from which we can re-start the controller
        controller_interface::CallbackReturn on_deactivate(
            const rclcpp_lifecycle::State & previous_state) override;

        //called once every cycle to update --> use realtime tools within this
        controller_interface::return_type update(
            const rclcpp::Time & time, const rclcpp::Duration & period) override;
    private:
        
        // Parameters from ROS for controller
        std::shared_ptr<ParamListener> param_listener_;
        Params params_;
        
        //store the robot description as a URDF string
        std::string urdf_; 

        //read robot description from parameter server
        bool getRobotDescriptionFromServer();
        
        //names of all joints to monitor
        std::vector<std::string> joint_names_;
        unsigned int n_joints_;
        
        template<typename T>
          using InterfaceReferences = std::vector<std::vector<std::reference_wrapper<T>>>;
        //reference to the state interface
        InterfaceReferences<hardware_interface::LoanedStateInterface> joint_state_interface_;

        const std::vector<std::string> allowed_state_interface_types_ = {
          hardware_interface::HW_IF_POSITION,
          hardware_interface::HW_IF_VELOCITY,
          hardware_interface::HW_IF_ACCELERATION
         // hardware_interface::HW_IF_EFFORT,
        };

        // ---- Lab 2, Part 1: forward kinematics + TF publishing ----
        std::string base_frame_, tip_frame_;
        KDL::Chain chain_;
        std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
        KDL::JntArray q_;
        //for each joint in the KDL chain: its index in joint_names_
        std::vector<size_t> chain_to_param_;

        //realtime-safe publisher on /tf
        using TfPublisher = realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>;
        std::shared_ptr<rclcpp::Publisher<tf2_msgs::msg::TFMessage>> tf_pub_;
        std::unique_ptr<TfPublisher> rt_tf_pub_;

        //time since last publish (for throttling)
        double elapsed_ = 0.0;

  };


};

#endif
