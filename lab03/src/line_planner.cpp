#include <atomic>
#include <chrono>
#include <condition_variable>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "lab03/srv/plan_line.hpp"
#include "lab03/trapezoidal_profile.hpp"

using Vector6d = Eigen::Matrix<double, 6, 1>;

namespace
{
Eigen::Isometry3d toEigen(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() << pose.position.x, pose.position.y, pose.position.z;
  const auto & o = pose.orientation;
  T.linear() = Eigen::Quaterniond(o.w, o.x, o.y, o.z).normalized().toRotationMatrix();
  return T;
}

geometry_msgs::msg::Pose toMsg(const Eigen::Isometry3d & T)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = T.translation().x();
  pose.position.y = T.translation().y();
  pose.position.z = T.translation().z();
  const Eigen::Quaterniond q(T.linear());
  pose.orientation.w = q.w();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  return pose;
}

geometry_msgs::msg::Twist toMsg(const Vector6d & v)
{
  geometry_msgs::msg::Twist twist;
  twist.linear.x = v[0];
  twist.linear.y = v[1];
  twist.linear.z = v[2];
  twist.angular.x = v[3];
  twist.angular.y = v[4];
  twist.angular.z = v[5];
  return twist;
}
}

// Straight-line trajectory from start to goal. The position moves along the
// line p(s) = p0 + s (p1 - p0) and the orientation rotates about one fixed axis,
// R(s) = R0 * AngleAxis(s * angle, axis), with s(t) a trapezoidal profile.
struct LineTrajectory
{
  Eigen::Isometry3d start;
  Eigen::Isometry3d goal;
  Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();  // rotation axis in the start frame
  double angle = 0.0;
  lab03::TrapezoidalProfile profile{1.0, 1.0};

  std::vector<double> times;
  std::vector<Eigen::Isometry3d> waypoints;
  std::vector<Vector6d> velocities;  // velocities[i]: waypoint i -> i + 1, in base frame

  Eigen::Isometry3d at(double s) const
  {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = start.translation() + s * (goal.translation() - start.translation());
    T.linear() = start.linear() * Eigen::AngleAxisd(s * angle, axis).toRotationMatrix();
    return T;
  }
};

class LinePlanner : public rclcpp::Node
{
public:
  LinePlanner()
  : Node("line_planner")
  {
    base_frame_ = declare_parameter<std::string>("base_frame", "world");
    ee_frame_ = declare_parameter<std::string>("ee_frame", "tool_link");
    max_lin_vel_ = declare_parameter<double>("max_linear_velocity", 0.2);
    max_lin_acc_ = declare_parameter<double>("max_linear_acceleration", 0.1);
    max_ang_vel_ = declare_parameter<double>("max_angular_velocity", 0.5);
    max_ang_acc_ = declare_parameter<double>("max_angular_acceleration", 0.25);
    num_waypoints_ = declare_parameter<int>("num_waypoints", 50);
    log_rate_ = declare_parameter<double>("log_rate", 100.0);
    settle_time_ = declare_parameter<double>("settle_time", 1.0);
    log_dir_ = declare_parameter<std::string>("log_dir", "");
    const std::string cmd_topic = declare_parameter<std::string>(
      "cmd_topic", "/cartesian_velocity_controller/cmd_vel");

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_topic, 10);
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10,
      [this](sensor_msgs::msg::JointState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(joint_mutex_);
        last_joint_state_ = msg;
      });
    service_ = create_service<lab03::srv::PlanLine>(
      "plan_line",
      [this](
        const std::shared_ptr<lab03::srv::PlanLine::Request> request,
        std::shared_ptr<lab03::srv::PlanLine::Response> response) {
        handleRequest(*request, *response);
      });
    log_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / log_rate_), [this]() {logSample();});

    RCLCPP_INFO(get_logger(), "Line planner ready: %s -> %s, commands on %s",
      base_frame_.c_str(), ee_frame_.c_str(), cmd_topic.c_str());
  }

  // Blocks until a trajectory is queued for execution, or times out.
  std::optional<LineTrajectory> waitForTrajectory(std::chrono::milliseconds timeout)
  {
    std::unique_lock<std::mutex> lock(queue_mutex_);
    queue_cv_.wait_for(lock, timeout, [this]() {return pending_.has_value();});
    std::optional<LineTrajectory> trajectory = std::move(pending_);
    pending_.reset();
    return trajectory;
  }

  // Open-loop execution: the waypoints are equidistant in time, so each segment
  // command is held for the same period and then replaced by the next one.
  void execute(const LineTrajectory & trajectory)
  {
    RCLCPP_INFO(get_logger(), "Executing %zu segments over %.2f s",
      trajectory.velocities.size(), trajectory.profile.duration());

    {
      std::lock_guard<std::mutex> lock(log_mutex_);
      log_rows_.clear();
      log_trajectory_ = trajectory;
      log_start_ = std::chrono::steady_clock::now();
      current_cmd_.setZero();
    }
    executing_ = true;

    const auto start = std::chrono::steady_clock::now();
    for (size_t i = 0; i < trajectory.velocities.size() && rclcpp::ok(); ++i) {
      setCommand(trajectory.velocities[i]);
      std::this_thread::sleep_until(
        start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(trajectory.times[i + 1])));
    }
    setCommand(Vector6d::Zero());

    std::this_thread::sleep_for(std::chrono::duration<double>(settle_time_));
    executing_ = false;
    writeLog();
  }

private:
  void handleRequest(
    const lab03::srv::PlanLine::Request & request,
    lab03::srv::PlanLine::Response & response)
  {
    if (executing_) {
      response.success = false;
      response.message = "A trajectory is already executing";
      return;
    }

    Eigen::Isometry3d start = toEigen(request.start);
    if (request.use_current_pose) {
      auto current = lookupEePose();
      if (!current) {
        response.success = false;
        response.message = "Could not look up " + base_frame_ + " -> " + ee_frame_ + " in tf";
        return;
      }
      start = *current;
    }

    // Re-read the limits so they can be changed with `ros2 param set` between runs.
    max_lin_vel_ = get_parameter("max_linear_velocity").as_double();
    max_lin_acc_ = get_parameter("max_linear_acceleration").as_double();
    max_ang_vel_ = get_parameter("max_angular_velocity").as_double();
    max_ang_acc_ = get_parameter("max_angular_acceleration").as_double();
    num_waypoints_ = get_parameter("num_waypoints").as_int();

    const int n = request.num_waypoints > 0 ? request.num_waypoints : num_waypoints_;
    std::string error;
    Eigen::Isometry3d goal = toEigen(request.goal);
    if (request.keep_orientation) {
      goal.linear() = start.linear();
    }
    auto trajectory = plan(start, goal, n, error);
    if (!trajectory) {
      response.success = false;
      response.message = error;
      return;
    }

    response.duration = trajectory->profile.duration();
    response.times = trajectory->times;
    for (const auto & T : trajectory->waypoints) {
      response.waypoints.push_back(toMsg(T));
    }
    for (const auto & v : trajectory->velocities) {
      response.velocities.push_back(toMsg(v));
    }

    // Integrating the commands must land exactly on the goal.
    Eigen::Vector3d p = start.translation();
    for (size_t i = 0; i < trajectory->velocities.size(); ++i) {
      p += trajectory->velocities[i].head<3>() * (trajectory->times[i + 1] - trajectory->times[i]);
    }
    const double end_error = (p - trajectory->goal.translation()).norm();

    std::ostringstream msg;
    msg << "Planned " << n << " waypoints over " << trajectory->profile.duration()
        << " s (accelerate for " << trajectory->profile.accelerationTime()
        << " s); integrated commands end " << end_error << " m from the goal";
    response.success = true;
    response.message = msg.str();
    RCLCPP_INFO(get_logger(), "%s", response.message.c_str());

    if (request.execute) {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      pending_ = std::move(*trajectory);
      queue_cv_.notify_one();
      response.message += "; queued for execution";
    }
  }

  std::optional<LineTrajectory> plan(
    const Eigen::Isometry3d & start, const Eigen::Isometry3d & goal, int n, std::string & error)
  {
    if (n < 2) {
      error = "Need at least 2 waypoints";
      return std::nullopt;
    }

    LineTrajectory trajectory;
    trajectory.start = start;
    trajectory.goal = goal;
    const Eigen::AngleAxisd rotation(start.linear().transpose() * goal.linear());
    trajectory.angle = rotation.angle();
    if (trajectory.angle > 1e-9) {
      trajectory.axis = rotation.axis();
    }
    const double length = (goal.translation() - start.translation()).norm();

    if (length < 1e-6 && trajectory.angle < 1e-6) {
      error = "Start and goal poses are the same";
      return std::nullopt;
    }

    // s goes from 0 to 1, so the limits on ds/dt and d2s/dt2 are the Cartesian
    // limits divided by the distance; the tighter of translation and rotation wins.
    const double inf = std::numeric_limits<double>::infinity();
    const double s_vel = std::min(
      length > 1e-6 ? max_lin_vel_ / length : inf,
      trajectory.angle > 1e-6 ? max_ang_vel_ / trajectory.angle : inf);
    const double s_acc = std::min(
      length > 1e-6 ? max_lin_acc_ / length : inf,
      trajectory.angle > 1e-6 ? max_ang_acc_ / trajectory.angle : inf);
    trajectory.profile = lab03::TrapezoidalProfile(s_vel, s_acc);

    const double duration = trajectory.profile.duration();
    std::vector<double> s(n);
    for (int i = 0; i < n; ++i) {
      const double t = duration * i / (n - 1);
      trajectory.times.push_back(t);
      s[i] = trajectory.profile.position(t);
      trajectory.waypoints.push_back(trajectory.at(s[i]));
    }

    const Eigen::Vector3d dp = goal.translation() - start.translation();
    const Eigen::Vector3d axis_base = start.linear() * trajectory.axis;
    for (int i = 0; i + 1 < n; ++i) {
      const double dt = trajectory.times[i + 1] - trajectory.times[i];
      const double ds = s[i + 1] - s[i];
      Vector6d v;
      v.head<3>() = dp * ds / dt;
      v.tail<3>() = axis_base * trajectory.angle * ds / dt;
      trajectory.velocities.push_back(v);
    }
    return trajectory;
  }

  std::optional<Eigen::Isometry3d> lookupEePose()
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(base_frame_, ee_frame_, tf2::TimePointZero);
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      const auto & p = tf.transform.translation;
      const auto & q = tf.transform.rotation;
      T.translation() << p.x, p.y, p.z;
      T.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
      return T;
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  void setCommand(const Vector6d & v)
  {
    cmd_pub_->publish(toMsg(v));
    std::lock_guard<std::mutex> lock(log_mutex_);
    current_cmd_ = v;
  }

  void logSample()
  {
    if (!executing_) {
      return;
    }
    const auto actual = lookupEePose();
    sensor_msgs::msg::JointState::SharedPtr joints;
    {
      std::lock_guard<std::mutex> lock(joint_mutex_);
      joints = last_joint_state_;
    }

    std::lock_guard<std::mutex> lock(log_mutex_);
    const double t = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - log_start_).count();
    const auto & trajectory = *log_trajectory_;
    const double s = trajectory.profile.position(t);
    const Eigen::Isometry3d planned = trajectory.at(s);
    const double nan = std::numeric_limits<double>::quiet_NaN();

    std::vector<double> row{t, s};
    const Eigen::Quaterniond qp(planned.linear());
    row.insert(row.end(), {planned.translation().x(), planned.translation().y(),
        planned.translation().z(), qp.x(), qp.y(), qp.z(), qp.w()});
    if (actual) {
      const Eigen::Quaterniond qa(actual->linear());
      row.insert(row.end(), {actual->translation().x(), actual->translation().y(),
          actual->translation().z(), qa.x(), qa.y(), qa.z(), qa.w()});
      row.push_back((actual->translation() - planned.translation()).norm());
      row.push_back(Eigen::AngleAxisd(planned.linear().transpose() * actual->linear()).angle());
    } else {
      row.insert(row.end(), 9, nan);
    }
    for (int i = 0; i < 6; ++i) {
      row.push_back(current_cmd_[i]);
    }

    if (joints) {
      if (log_joint_names_.empty()) {
        log_joint_names_ = joints->name;
      }
      for (const auto & name : log_joint_names_) {
        double position = nan;
        double velocity = nan;
        for (size_t k = 0; k < joints->name.size(); ++k) {
          if (joints->name[k] == name) {
            position = joints->position.size() > k ? joints->position[k] : nan;
            velocity = joints->velocity.size() > k ? joints->velocity[k] : nan;
          }
        }
        row.push_back(position);
        row.push_back(velocity);
      }
    } else {
      row.insert(row.end(), 2 * log_joint_names_.size(), nan);
    }
    log_rows_.push_back(row);
  }

  void writeLog()
  {
    std::lock_guard<std::mutex> lock(log_mutex_);
    if (log_dir_.empty()) {
      RCLCPP_INFO(get_logger(), "Done (log_dir not set, no CSV written)");
      return;
    }
    std::filesystem::create_directories(log_dir_);
    const std::time_t now = std::time(nullptr);
    std::ostringstream name;
    name << log_dir_ << "/line_" << std::put_time(std::localtime(&now), "%Y%m%d_%H%M%S") << ".csv";

    std::ofstream csv(name.str());
    csv << "t,s,plan_x,plan_y,plan_z,plan_qx,plan_qy,plan_qz,plan_qw,"
        << "act_x,act_y,act_z,act_qx,act_qy,act_qz,act_qw,pos_error,rot_error,"
        << "cmd_vx,cmd_vy,cmd_vz,cmd_wx,cmd_wy,cmd_wz";
    for (const auto & joint : log_joint_names_) {
      csv << ",q_" << joint << ",dq_" << joint;
    }
    csv << "\n" << std::setprecision(9);
    const size_t columns = 24 + 2 * log_joint_names_.size();
    for (const auto & row : log_rows_) {
      for (size_t i = 0; i < columns; ++i) {
        csv << (i ? "," : "") << (i < row.size() ? row[i] : std::nan(""));
      }
      csv << "\n";
    }
    RCLCPP_INFO(get_logger(), "Done, wrote %zu samples to %s", log_rows_.size(), name.str().c_str());
  }

  std::string base_frame_;
  std::string ee_frame_;
  double max_lin_vel_;
  double max_lin_acc_;
  double max_ang_vel_;
  double max_ang_acc_;
  int num_waypoints_;
  double log_rate_;
  double settle_time_;
  std::string log_dir_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Service<lab03::srv::PlanLine>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr log_timer_;

  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::optional<LineTrajectory> pending_;
  std::atomic<bool> executing_{false};

  std::mutex joint_mutex_;
  sensor_msgs::msg::JointState::SharedPtr last_joint_state_;

  std::mutex log_mutex_;
  std::optional<LineTrajectory> log_trajectory_;
  std::chrono::steady_clock::time_point log_start_;
  Vector6d current_cmd_ = Vector6d::Zero();
  std::vector<std::string> log_joint_names_;
  std::vector<std::vector<double>> log_rows_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LinePlanner>();

  // Callbacks (service, tf, joint states, logging) run on their own threads,
  // so the main loop below can block while it executes a trajectory.
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});

  while (rclcpp::ok()) {
    if (auto trajectory = node->waitForTrajectory(std::chrono::milliseconds(100))) {
      node->execute(*trajectory);
    }
  }

  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
