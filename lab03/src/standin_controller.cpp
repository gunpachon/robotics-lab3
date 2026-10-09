// Stand-in for the Part 2 Cartesian velocity controller, used to test the
// planner before the real ros2_control plugin is ready. It runs the same
// control law as a separate node: it reads q from /joint_states and sends
// joint velocities to rrbot's forward velocity controller.
//
//   p_d  <- p_d + xdot_d * dt
//   e     = p_d - FK(q)
//   u     = Kp e + xdot_d
//   qdot  = J^+(q) u          (damped pseudo-inverse, only the rows in dof_mask)

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/twist.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl/treefksolverpos_recursive.hpp>
#include <kdl/treejnttojacsolver.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

using Vector6d = Eigen::Matrix<double, 6, 1>;

class StandinController : public rclcpp::Node
{
public:
  StandinController()
  : Node("standin_controller")
  {
    const std::string urdf = declare_parameter<std::string>("robot_description", "");
    ee_frame_ = declare_parameter<std::string>("ee_frame", "tool_link");
    const auto kp = declare_parameter<std::vector<double>>("kp", {2.0, 2.0, 2.0, 2.0, 2.0, 2.0});
    const auto mask = declare_parameter<std::vector<double>>(
      "dof_mask", {1.0, 1.0, 1.0, 1.0, 1.0, 1.0});
    damping_ = declare_parameter<double>("damping", 0.01);
    max_joint_velocity_ = declare_parameter<double>("max_joint_velocity", 1.0);
    home_q_ = declare_parameter<std::vector<double>>("home_q", std::vector<double>{});
    home_gain_ = declare_parameter<double>("home_gain", 1.0);
    command_joints_ = declare_parameter<std::vector<std::string>>(
      "command_joints", {"joint1", "joint2"});
    const double rate = declare_parameter<double>("rate", 200.0);
    const std::string cmd_topic = declare_parameter<std::string>(
      "cmd_topic", "/cartesian_velocity_controller/cmd_vel");
    const std::string joint_cmd_topic = declare_parameter<std::string>(
      "joint_cmd_topic", "/forward_position_controller/commands");

    if (kp.size() != 6 || mask.size() != 6) {
      throw std::runtime_error("kp and dof_mask must have 6 values");
    }
    for (int i = 0; i < 6; ++i) {
      kp_[i] = kp[i];
      if (mask[i] != 0.0) {
        rows_.push_back(i);
      }
    }

    if (!kdl_parser::treeFromString(urdf, tree_)) {
      throw std::runtime_error("Cannot parse robot_description into a KDL tree");
    }
    kdl_joint_names_.resize(tree_.getNrOfJoints());
    for (const auto & [name, element] : tree_.getSegments()) {
      const KDL::Joint & joint = GetTreeElementSegment(element).getJoint();
      if (joint.getType() != KDL::Joint::None) {
        kdl_joint_names_[GetTreeElementQNr(element)] = joint.getName();
      }
    }
    for (const auto & joint : command_joints_) {
      const auto it = std::find(kdl_joint_names_.begin(), kdl_joint_names_.end(), joint);
      if (it == kdl_joint_names_.end()) {
        throw std::runtime_error("Command joint '" + joint + "' is not in the URDF");
      }
      command_index_.push_back(it - kdl_joint_names_.begin());
    }
    if (!home_q_.empty() && home_q_.size() != command_joints_.size()) {
      throw std::runtime_error("home_q must have one value per command joint");
    }
    homing_ = !home_q_.empty();

    fk_solver_ = std::make_unique<KDL::TreeFkSolverPos_recursive>(tree_);
    jac_solver_ = std::make_unique<KDL::TreeJntToJacSolver>(tree_);
    q_ = Eigen::VectorXd::Zero(tree_.getNrOfJoints());

    joint_cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(joint_cmd_topic, 10);
    // The initial command is zero velocity.
    twist_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_topic, 10, [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        xdot_d_ << msg->linear.x, msg->linear.y, msg->linear.z,
          msg->angular.x, msg->angular.y, msg->angular.z;
      });
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10, [this](sensor_msgs::msg::JointState::SharedPtr msg) {
        for (size_t k = 0; k < msg->name.size() && k < msg->position.size(); ++k) {
          const auto it = std::find(kdl_joint_names_.begin(), kdl_joint_names_.end(), msg->name[k]);
          if (it != kdl_joint_names_.end()) {
            q_[it - kdl_joint_names_.begin()] = msg->position[k];
          }
        }
        have_q_ = true;
      });
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {update();});

    RCLCPP_INFO(get_logger(), "Stand-in controller: %zu task rows, %s",
      rows_.size(), homing_ ? "moving to home_q first" : "starting at the current pose");
  }

private:
  void update()
  {
    if (!have_q_) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    const double dt = started_ ? std::chrono::duration<double>(now - last_update_).count() : 0.0;
    last_update_ = now;
    started_ = true;

    Eigen::VectorXd qdot = Eigen::VectorXd::Zero(q_.size());

    if (homing_) {
      double error = 0.0;
      for (size_t j = 0; j < command_index_.size(); ++j) {
        const double e = home_q_[j] - q_[command_index_[j]];
        qdot[command_index_[j]] = home_gain_ * e;
        error = std::max(error, std::abs(e));
      }
      if (error < 1e-3) {
        homing_ = false;
        RCLCPP_INFO(get_logger(), "Reached home_q, Cartesian control active");
      }
      publish(qdot);
      return;
    }

    const Eigen::Isometry3d T = fk(q_);
    if (!initialized_) {
      T_d_ = T;  // p_d(0) is the pose at the start, from FK
      initialized_ = true;
    }

    // p_d(i) = p_d(i-1) + xdot_d dt, with the orientation rotated by omega dt
    T_d_.translation() += xdot_d_.head<3>() * dt;
    const Eigen::Vector3d w = xdot_d_.tail<3>();
    if (w.norm() > 1e-12) {
      T_d_.linear() = Eigen::AngleAxisd(w.norm() * dt, w.normalized()).toRotationMatrix() *
        T_d_.linear();
    }

    Vector6d e;
    e.head<3>() = T_d_.translation() - T.translation();
    const Eigen::AngleAxisd rot_error(T_d_.linear() * T.linear().transpose());
    e.tail<3>() = rot_error.angle() * rot_error.axis();

    const Vector6d u_full = kp_.cwiseProduct(e) + xdot_d_;
    const Eigen::MatrixXd J_full = jacobian(q_);
    const int m = rows_.size();
    Eigen::VectorXd u(m);
    Eigen::MatrixXd J(m, J_full.cols());
    for (int r = 0; r < m; ++r) {
      u[r] = u_full[rows_[r]];
      J.row(r) = J_full.row(rows_[r]);
    }

    const Eigen::MatrixXd JJt = J * J.transpose() +
      damping_ * damping_ * Eigen::MatrixXd::Identity(m, m);
    qdot = J.transpose() * JJt.ldlt().solve(u);
    publish(qdot);
  }

  void publish(Eigen::VectorXd qdot)
  {
    // Scale the whole vector so the direction of motion is kept.
    const double peak = qdot.cwiseAbs().maxCoeff();
    if (peak > max_joint_velocity_) {
      qdot *= max_joint_velocity_ / peak;
    }
    std_msgs::msg::Float64MultiArray msg;
    for (const auto idx : command_index_) {
      msg.data.push_back(qdot[idx]);
    }
    joint_cmd_pub_->publish(msg);
  }

  Eigen::Isometry3d fk(const Eigen::VectorXd & q)
  {
    KDL::JntArray q_kdl(q.size());
    q_kdl.data = q;
    KDL::Frame f;
    fk_solver_->JntToCart(q_kdl, f, ee_frame_);
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() << f.p.x(), f.p.y(), f.p.z();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        T.linear()(r, c) = f.M(r, c);
      }
    }
    return T;
  }

  Eigen::MatrixXd jacobian(const Eigen::VectorXd & q)
  {
    KDL::JntArray q_kdl(q.size());
    q_kdl.data = q;
    KDL::Jacobian J(q.size());
    jac_solver_->JntToJac(q_kdl, J, ee_frame_);
    return J.data;
  }

  std::string ee_frame_;
  Vector6d kp_;
  std::vector<int> rows_;
  double damping_;
  double max_joint_velocity_;
  std::vector<double> home_q_;
  double home_gain_;
  std::vector<std::string> command_joints_;
  std::vector<size_t> command_index_;

  KDL::Tree tree_;
  std::vector<std::string> kdl_joint_names_;
  std::unique_ptr<KDL::TreeFkSolverPos_recursive> fk_solver_;
  std::unique_ptr<KDL::TreeJntToJacSolver> jac_solver_;

  Eigen::VectorXd q_;
  bool have_q_ = false;
  bool homing_ = false;
  bool initialized_ = false;
  bool started_ = false;
  std::chrono::steady_clock::time_point last_update_;
  Eigen::Isometry3d T_d_ = Eigen::Isometry3d::Identity();
  Vector6d xdot_d_ = Vector6d::Zero();

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr joint_cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StandinController>());
  rclcpp::shutdown();
  return 0;
}
