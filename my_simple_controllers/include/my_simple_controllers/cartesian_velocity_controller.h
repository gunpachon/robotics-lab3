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

#include "cartesian_velocity_controller_parameters.hpp"

namespace my_simple_controllers {
  class CartesianVelocityController : public controller_interface::ControllerInterface {
    public:
        controller_interface::InterfaceConfiguration command_interface_configuration() const override;
        controller_interface::InterfaceConfiguration state_interface_configuration() const override;
        controller_interface::CallbackReturn on_init() override;
        controller_interface::CallbackReturn on_configure(
            const rclcpp_lifecycle::State & previous_state) override;

        controller_interface::CallbackReturn on_activate(
            const rclcpp_lifecycle::State & previous_state) override;
        controller_interface::CallbackReturn on_deactivate(
            const rclcpp_lifecycle::State & previous_state) override;

        controller_interface::return_type update(
            const rclcpp::Time & time, const rclcpp::Duration & period) override;
    private:

        std::shared_ptr<cartesian_velocity_controller::ParamListener> param_listener_;
        cartesian_velocity_controller::Params params_;

        std::string urdf_;

        bool getRobotDescriptionFromServer();

        void commandZeroVelocity();

        std::vector<std::string> joint_names_;
        unsigned int n_joints_ = 0;

        template<typename T>
          using InterfaceReferences = std::vector<std::reference_wrapper<T>>;
        InterfaceReferences<hardware_interface::LoanedStateInterface> position_state_;
        InterfaceReferences<hardware_interface::LoanedStateInterface> velocity_state_;
        InterfaceReferences<hardware_interface::LoanedCommandInterface> velocity_command_;

        std::string base_frame_, tip_frame_;
        KDL::Chain chain_;
        std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
        std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;
        std::vector<size_t> chain_to_param_;

        KDL::JntArray q_;
        KDL::JntArray qdot_;
        KDL::Jacobian jac_;
        KDL::Frame x_des_;
        Eigen::Matrix<double, 6, 1> kp_;
        Eigen::VectorXd qdot_cmd_;

        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_sub_;
        realtime_tools::RealtimeBuffer<KDL::Twist> command_buffer_;

  };

};

#endif
