#ifndef CARTESIAN_VELOCITY_CONTROLLER_H
#define CARTESIAN_VELOCITY_CONTROLLER_H

#include <rclcpp/rclcpp.hpp>
#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include <realtime_tools/realtime_buffer.h>
#include <geometry_msgs/msg/twist.hpp>

#include <kdl/chain.hpp>
#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>

#include <Eigen/Dense>

#include <memory>
#include <string>
#include <vector>

//auto-gernerated by generate_parameters library
#include "cartesian_velocity_controller_parameters.hpp"

namespace my_simple_controllers {

  class CartesianVelocityController : public controller_interface::ControllerInterface {
    public:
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
        std::shared_ptr<cartesian_velocity_controller::ParamListener> param_listener_;
        cartesian_velocity_controller::Params params_;

        //store the robot description as a URDF string
        std::string urdf_;

        //read robot description from parameter server
        bool getRobotDescriptionFromServer();

        //send zero velocity to all joints
        void commandZeroVelocity();

        //names of all joints to control
        std::vector<std::string> joint_names_;
        unsigned int n_joints_ = 0;

        //interfaces, ordered like joint_names_
        template<typename T>
          using InterfaceReferences = std::vector<std::reference_wrapper<T>>;
        InterfaceReferences<hardware_interface::LoanedStateInterface> position_state_;
        InterfaceReferences<hardware_interface::LoanedStateInterface> velocity_state_;
        InterfaceReferences<hardware_interface::LoanedCommandInterface> velocity_command_;

        // ---- robot model ----
        std::string base_frame_, tip_frame_;
        KDL::Chain chain_;
        std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
        std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;
        //for each joint in the KDL chain: its index in joint_names_
        std::vector<size_t> chain_to_param_;

        // ---- controller state (all in KDL chain order, allocated in on_configure) ----
        KDL::JntArray q_;        //current configuration
        KDL::JntArray qdot_;     //current configuration-space velocity
        KDL::Jacobian jac_;      //J(q), 6 x n
        KDL::Frame x_des_;       //desired end effector pose p_d
        Eigen::Matrix<double, 6, 1> kp_;
        Eigen::VectorXd qdot_cmd_;

        // ---- Cartesian velocity command (written by subscriber, read in update) ----
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_sub_;
        realtime_tools::RealtimeBuffer<KDL::Twist> command_buffer_;

  };


};

#endif
