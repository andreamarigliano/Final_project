#include <algorithm>
#include <atomic>
#include <chrono>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_msgs/msg/empty.hpp>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <std_msgs/msg/bool.hpp>
#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/tree.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <Eigen/Cholesky>
#include <kdl_parser/kdl_parser.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace sample_library_arm_controller
{

class GravityHoldController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override
  {
    auto_declare<bool>("test_motion", false);
    auto_declare<bool>("cartesian_test", false);
    auto_declare<std::vector<double>>(
      "cartesian_delta", {0.0, 0.0, 0.05});
    auto_declare<std::vector<double>>("home_positions",
      {0.0, -1.57, 1.57, -1.57, -1.57, 0.0});
    auto_declare<std::string>(
      "description_file", "/tmp/library_ur5e_effort.urdf");
    auto_declare<std::string>("root_link", "base_link");
    auto_declare<std::string>("tip_link", "tool0");
    auto_declare<std::vector<double>>(
      "kp", {120.0, 180.0, 120.0, 40.0, 30.0, 20.0});
    auto_declare<std::vector<double>>(
      "kd", {25.0, 35.0, 25.0, 8.0, 6.0, 4.0});
    auto_declare<std::vector<double>>(
      "torque_limits", {100.0, 100.0, 80.0, 20.0, 20.0, 20.0});
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override
  {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto & joint : joints_) {
      config.names.push_back(joint + "/effort");
    }
    return config;
  }

  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override
  {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto & joint : joints_) {
      config.names.push_back(joint + "/position");
      config.names.push_back(joint + "/velocity");
    }
    return config;
  }

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State &) override
  {
    cartesian_enabled_ =
      get_node()->get_parameter("cartesian_test").as_bool();
    cartesian_delta_ =
      get_node()->get_parameter("cartesian_delta").as_double_array();

    if (cartesian_delta_.size() != 3) {
      return controller_interface::CallbackReturn::ERROR;
    }
    double displacement_squared = 0.0;
    for (const double value : cartesian_delta_) {
      if (!std::isfinite(value)) {
        return controller_interface::CallbackReturn::ERROR;
      }
      displacement_squared += value * value;
    }
    if (displacement_squared > 0.01) {
      RCLCPP_ERROR(get_node()->get_logger(),
        "This test allows a maximum Cartesian displacement of 0.10 m.");
      return controller_interface::CallbackReturn::ERROR;
    }
    test_motion_ = get_node()->get_parameter("test_motion").as_bool();
    home_ = get_node()->get_parameter("home_positions").as_double_array();
    if (home_.size() != 6) {
      return controller_interface::CallbackReturn::ERROR;
    }
    for (const double value : home_) {
      if (!std::isfinite(value)) {
        return controller_interface::CallbackReturn::ERROR;
      }
    }
    kp_ = get_node()->get_parameter("kp").as_double_array();
    kd_ = get_node()->get_parameter("kd").as_double_array();
    limits_ = get_node()->get_parameter("torque_limits").as_double_array();

    if (kp_.size() != 6 || kd_.size() != 6 || limits_.size() != 6) {
      RCLCPP_ERROR(get_node()->get_logger(), "Expected six gains and limits.");
      return controller_interface::CallbackReturn::ERROR;
    }
    for (size_t i = 0; i < 6; ++i) {
      if (!std::isfinite(kp_[i]) || !std::isfinite(kd_[i]) ||
          !std::isfinite(limits_[i]) ||
          kp_[i] < 0.0 || kd_[i] < 0.0 || limits_[i] <= 0.0) {
        return controller_interface::CallbackReturn::ERROR;
      }
    }

    KDL::Tree tree;
    const auto file =
      get_node()->get_parameter("description_file").as_string();
    const auto root = get_node()->get_parameter("root_link").as_string();
    const auto tip = get_node()->get_parameter("tip_link").as_string();

    if (!kdl_parser::treeFromFile(file, tree) ||
        !tree.getChain(root, tip, chain_) ||
        chain_.getNrOfJoints() != 6) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Cannot build six-joint KDL chain: %s -> %s", root.c_str(), tip.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }

    size_t index = 0;
    for (unsigned int i = 0; i < chain_.getNrOfSegments(); ++i) {
      const auto & joint = chain_.getSegment(i).getJoint();
      if (joint.getType() != KDL::Joint::None) {
        if (joint.getName() != joints_[index++]) {
          RCLCPP_ERROR(get_node()->get_logger(), "Unexpected KDL joint order.");
          return controller_interface::CallbackReturn::ERROR;
        }
      }
    }

    q_.resize(6);
    trial_q_.resize(6);
    jacobian_.resize(6);
    trial_jacobian_.resize(6);
    fk_solver_ =
      std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    jac_solver_ =
      std::make_unique<KDL::ChainJntToJacSolver>(chain_);
    gravity_.resize(6);
    qdot_.resize(6);
    coriolis_.resize(6);
    mass_.resize(6);
    dynamics_ = std::make_unique<KDL::ChainDynParam>(
      chain_, KDL::Vector(0.0, 0.0, -9.81));

    target_subscription_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
      "~/approach_pose", 1,
      [this, root](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        const auto & position = msg->pose.position;
        const auto & orientation = msg->pose.orientation;
        if (!home_ready_.load()) {
          RCLCPP_WARN(get_node()->get_logger(), "APPROACH REJECTED: arm not settled in HOME.");
          return;
        }
        if (msg->header.frame_id != root ||
            !std::isfinite(position.x) || !std::isfinite(position.y) ||
            !std::isfinite(position.z) || orientation.x != 0.0 || orientation.y != 0.0 ||
            !std::isfinite(orientation.z) || !std::isfinite(orientation.w) ||
            std::abs(std::hypot(orientation.z, orientation.w) - 1.0) > 1e-6) {
          RCLCPP_WARN(get_node()->get_logger(), "Approach rejected: HOME/frame/coordinates.");
          return;
        }
        const double age = (get_node()->now() - rclcpp::Time(msg->header.stamp)).seconds();
        if (age < -0.1 || age > 0.75) {
          RCLCPP_WARN(get_node()->get_logger(), "APPROACH REJECTED: target age %.3f s.", age);
          return;
        }
        bool expected = false;
        if (!busy_.compare_exchange_strong(expected, true)) {
          RCLCPP_WARN(get_node()->get_logger(), "Approach already accepted; restart for another trial.");
          return;
        }
        target_buffer_.writeFromNonRT(
          {position.x, position.y, position.z, 2.0 * std::atan2(orientation.z, orientation.w)});
        pending_.store(true);
      });
    acceptance_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Bool>>(
      get_node()->create_publisher<std_msgs::msg::Bool>("~/approach_accepted", 1));
    completion_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Bool>>(
      get_node()->create_publisher<std_msgs::msg::Bool>("~/approach_complete", 1));
    heartbeat_subscription_ = get_node()->create_subscription<std_msgs::msg::Empty>(
      "~/approach_heartbeat", 1,
      [this](const std_msgs::msg::Empty::SharedPtr) {last_heartbeat_.store(steady_seconds());});
    lift_subscription_ = get_node()->create_subscription<std_msgs::msg::Empty>(
      "~/lift_request", 1,
      [this](const std_msgs::msg::Empty::SharedPtr) {lift_pending_.store(true);});
    deposit_subscription_ = get_node()->create_subscription<geometry_msgs::msg::PointStamped>(
      "~/deposit_target", 1,
      [this, root](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
        const auto & point = msg->point;
        const double age = (get_node()->now() - rclcpp::Time(msg->header.stamp)).seconds();
        if (msg->header.frame_id != root || age < -0.1 || age > 0.75 ||
            !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
          return;
        }
        deposit_buffer_.writeFromNonRT({point.x, point.y, point.z});
        deposit_pending_.store(true);
      });
    abort_subscription_ = get_node()->create_subscription<std_msgs::msg::Empty>(
      "~/abort_approach", 1,
      [this](const std_msgs::msg::Empty::SharedPtr) {abort_.store(true);});
    retreat_subscription_ = get_node()->create_subscription<std_msgs::msg::Empty>(
      "~/retreat_request", 1,
      [this](const std_msgs::msg::Empty::SharedPtr) {retreat_pending_.store(true);});
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State &) override
  {
    for (size_t i = 0; i < 6; ++i) {
      position_index_[i] = find_state(joints_[i] + "/position");
      velocity_index_[i] = find_state(joints_[i] + "/velocity");
      command_index_[i] = find_command(joints_[i] + "/effort");

      if (position_index_[i] < 0 || velocity_index_[i] < 0 ||
          command_index_[i] < 0) {
        RCLCPP_ERROR(get_node()->get_logger(), "Missing joint interface.");
        return controller_interface::CallbackReturn::ERROR;
      }

      reference_[i] = state_interfaces_[position_index_[i]].get_value();
      if (!std::isfinite(reference_[i])) {
        return controller_interface::CallbackReturn::ERROR;
      }
    }

    home_ready_.store(false);
    home_cartesian_ = KDL::Frame::Identity();
    home_yaw_delta_ = 0.0;
    busy_.store(false);
    pending_.store(false);
    lift_pending_.store(false);
    deposit_pending_.store(false);
    retreat_pending_.store(false);
    abort_.store(false);
    approach_active_ = false;
    completion_sent_ = false;
    acceptance_sent_ = false;
    failure_pending_ = false;
    elapsed_ = 0.0;
    cartesian_started_ = false;
    cartesian_reported_ = false;
    reported_ = false;
    peak_tracking_error_ = 0.0;
    saturated_updates_ = 0;
    RCLCPP_INFO(
      get_node()->get_logger(),
      "Inverse dynamics active. HOME transition: %s, duration 10 seconds.",
      test_motion_ ? "enabled" : "disabled");
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(
    const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    std::array<double, 6> velocity{};
    std::array<double, 6> torque{};
    std::array<double, 6> commanded_acceleration{};

    const double dt = period.seconds();
    if (!std::isfinite(dt) || dt <= 0.0) {
      stop();
      return controller_interface::return_type::ERROR;
    }
    elapsed_ += dt;

    // Smooth test: wait 3 seconds, then move joint 1 over 6 seconds.
    const double duration = 10.0;
    const double s = std::clamp((elapsed_ - 3.0) / duration, 0.0, 1.0);
    const double blend = 10.0 * std::pow(s, 3) -
      15.0 * std::pow(s, 4) + 6.0 * std::pow(s, 5);
    const double blend_velocity =
      (30.0 * s * s - 60.0 * s * s * s +
       30.0 * s * s * s * s) / duration;

    for (size_t i = 0; i < 6; ++i) {
      q_(i) = state_interfaces_[position_index_[i]].get_value();
      velocity[i] = state_interfaces_[velocity_index_[i]].get_value();
      if (!std::isfinite(q_(i)) || !std::isfinite(velocity[i])) {
        stop();
        return controller_interface::return_type::ERROR;
      }
    }

    for (size_t i = 0; i < 6; ++i) {
      qdot_(i) = velocity[i];
    }

    if (dynamics_->JntToMass(q_, mass_) < 0 ||
        dynamics_->JntToCoriolis(q_, qdot_, coriolis_) < 0 ||
        dynamics_->JntToGravity(q_, gravity_) < 0) {
      stop();
      return controller_interface::return_type::ERROR;
    }

    const double blend_acceleration =
      (60.0 * s - 180.0 * s * s + 120.0 * s * s * s) /
      (duration * duration);

    double max_error = 0.0;
    double max_velocity = 0.0;

    for (size_t i = 0; i < 6; ++i) {
      const double offset =
        test_motion_ ? home_[i] - reference_[i] : 0.0;
      const double desired_position = reference_[i] + offset * blend;
      const double desired_velocity = offset * blend_velocity;
      const double desired_acceleration = offset * blend_acceleration;
      const double error = desired_position - q_(i);

      commanded_acceleration[i] =
        desired_acceleration + kp_[i] * error +
        kd_[i] * (desired_velocity - velocity[i]);

      max_error = std::max(max_error, std::abs(error));
      max_velocity = std::max(max_velocity, std::abs(velocity[i]));
    }

    if (elapsed_ >= 3.0 && elapsed_ <= 13.0) {
      peak_tracking_error_ = std::max(peak_tracking_error_, max_error);
    }

    if (approach_active_ && !approach_finished_ &&
        steady_seconds() - last_heartbeat_.load() > 1.5) {abort_.store(true);}
    if (abort_.exchange(false) && approach_active_) {
      hold_here();
      for (size_t i = 0; i < 6; ++i) {commanded_acceleration[i] = -kd_[i] * qdot_(i);}
      RCLCPP_ERROR(get_node()->get_logger(), "APPROACH ABORTED: holding current joints.");
    }
    if (pending_.exchange(false)) {
      KDL::Frame actual;
      const auto target = *target_buffer_.readFromRT();
      if (fk_solver_->JntToCart(q_, actual) < 0 ||
          (KDL::Vector(target[0], target[1], target[2]) - actual.p).Norm() > 0.85) {
        busy_.store(false);
        RCLCPP_ERROR(get_node()->get_logger(), "APPROACH REJECTED: displacement/model.");
      } else {
        approach_target_ = KDL::Vector(target[0], target[1], target[2]);
        approach_yaw_ = target[3];
        approach_active_ = true;
        approach_finished_ = false;
        acceptance_sent_ = false;
        completion_sent_ = false;
        failure_pending_ = false;
        last_heartbeat_.store(steady_seconds());
        approach_stage_ = 0;
        cartesian_delta_ = {target[0] - actual.p.x(), target[1] - actual.p.y(), 0.0};
        cartesian_enabled_ = true;
        cartesian_started_ = false;
        RCLCPP_INFO(get_node()->get_logger(), "APPROACH: horizontal transfer, with yaw alignment, then vertical descent.");
      }
    }
    if (lift_pending_.exchange(false)) {
      if (approach_active_ && approach_stage_ == 1 && approach_finished_ && completion_sent_) {
        approach_stage_ = 2;
        approach_finished_ = false;
        completion_sent_ = false;
        last_heartbeat_.store(steady_seconds());
        cartesian_delta_ = {0.0, 0.0, 0.05};
        cartesian_started_ = false;
        RCLCPP_INFO(get_node()->get_logger(), "LIFT: vertical 50 mm with fixed orientation.");
      } else {
        RCLCPP_WARN(get_node()->get_logger(), "LIFT REJECTED: approach must be complete.");
      }
    }
    if (deposit_pending_.exchange(false)) {
      const auto point = *deposit_buffer_.readFromRT();
      const KDL::Vector target(point[0], point[1], point[2]);
      KDL::Frame actual;
      const double clearance_z = target.z() + 0.12;
      if (approach_active_ && approach_stage_ == 2 && approach_finished_ && completion_sent_ &&
          fk_solver_->JntToCart(q_, actual) >= 0 && (target - actual.p).Norm() < 0.65 &&
          clearance_z > actual.p.z() && clearance_z - actual.p.z() < 0.35) {
        deposit_target_ = target;
        approach_stage_ = 3;
        approach_finished_ = false;
        completion_sent_ = false;
        last_heartbeat_.store(steady_seconds());
        cartesian_delta_ = {0.0, 0.0, clearance_z - actual.p.z()};
        cartesian_started_ = false;
        RCLCPP_INFO(get_node()->get_logger(), "DEPOSIT: raise to transfer height.");
      } else {
        RCLCPP_WARN(get_node()->get_logger(), "DEPOSIT REJECTED: lift or clearance invalid.");
      }
    }
    if (retreat_pending_.exchange(false)) {
      if (approach_active_ && approach_stage_ == 5 && approach_finished_) {
        approach_stage_ = 6;
        approach_finished_ = false;
        completion_sent_ = false;
        last_heartbeat_.store(steady_seconds());
        cartesian_delta_ = {0.0, 0.0, 0.14};
        cartesian_started_ = false;
        RCLCPP_INFO(get_node()->get_logger(), "RETREAT: raise vertically out of storage.");
      } else {
        RCLCPP_WARN(get_node()->get_logger(), "RETREAT REJECTED: deposit stage 5 not completed.");
      }
    }
    if (cartesian_enabled_ && elapsed_ >= 16.0) {
      if (!compute_cartesian_acceleration(commanded_acceleration, dt)) {
        stop();
        return controller_interface::return_type::ERROR;
      }
    }

    if (approach_active_ && !acceptance_sent_ && acceptance_publisher_->trylock()) {
      acceptance_publisher_->msg_.data = true;
      acceptance_publisher_->unlockAndPublish();
      acceptance_sent_ = true;
    }
    if (failure_pending_ && completion_publisher_->trylock()) {
      completion_publisher_->msg_.data = false;
      completion_publisher_->unlockAndPublish();
      failure_pending_ = false;
    }
    if (approach_active_ && approach_finished_ && !completion_sent_ && completion_publisher_->trylock()) {
      completion_publisher_->msg_.data = true;
      completion_publisher_->unlockAndPublish();
      completion_sent_ = true;
      if (approach_stage_ == 7) {
        approach_active_ = false;
        approach_finished_ = false;
        cartesian_enabled_ = false;
        cartesian_started_ = false;
        acceptance_sent_ = false;
        completion_sent_ = false;
        busy_.store(false);
        home_ready_.store(true);
        for (size_t i = 0; i < 6; ++i) {
          reference_[i] = home_[i];
        }
        RCLCPP_INFO(get_node()->get_logger(), "HOME reached: arm ready for next sample.");
      }
    }

    bool saturated = false;
    for (size_t i = 0; i < 6; ++i) {
      double requested = gravity_(i) + coriolis_(i);
      for (size_t j = 0; j < 6; ++j) {
        requested += mass_(i, j) * commanded_acceleration[j];
      }

      if (!std::isfinite(requested)) {
        stop();
        return controller_interface::return_type::ERROR;
      }

      saturated = saturated || std::abs(requested) > limits_[i];
      torque[i] = std::clamp(requested, -limits_[i], limits_[i]);
    }

    if (saturated) {
      ++saturated_updates_;
    }

    for (size_t i = 0; i < 6; ++i) {
      command_interfaces_[command_index_[i]].set_value(torque[i]);
    }

    if (elapsed_ >= 16.0 && !busy_.load()) {
      home_ready_.store(max_error < 0.06 && max_velocity < 0.03);
    }
    if (elapsed_ >= 16.0 && !reported_) {
      reported_ = true;
      RCLCPP_INFO(
        get_node()->get_logger(),
        "HOME check | final error %.6f rad | velocity %.6f rad/s | "
        "peak tracking error %.6f rad | saturated updates %zu",
        max_error, max_velocity, peak_tracking_error_, saturated_updates_);
    }
    return controller_interface::return_type::OK;
  }

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State &) override
  {
    stop();
    return controller_interface::CallbackReturn::SUCCESS;
  }

private:

  bool compute_cartesian_acceleration(
    std::array<double, 6> & acceleration, double dt)
  {
    KDL::Frame actual;
    if (fk_solver_->JntToCart(q_, actual) < 0 ||
        jac_solver_->JntToJac(q_, jacobian_) < 0) {
      return false;
    }

    if (!cartesian_started_) {
      cartesian_started_ = true;
      cartesian_reported_ = false;
      cartesian_start_ = actual;
      if (approach_stage_ != 4 && approach_stage_ != 5 && approach_stage_ != 7 && approach_stage_ != 8) {
        lift_integral_.fill(0.0);
      }
      cartesian_yaw_delta_ = 0.0;
      if (approach_active_ && approach_stage_ == 0) {
        home_cartesian_ = actual;
        const double yaw = std::atan2(actual.M(1, 0), actual.M(0, 0));
        cartesian_yaw_delta_ = std::remainder(approach_yaw_ - yaw, 2.0 * std::acos(-1.0));
        home_yaw_delta_ = cartesian_yaw_delta_;
        RCLCPP_INFO(
          get_node()->get_logger(), "Yaw correction: %.4f rad.", cartesian_yaw_delta_);
      }
      cartesian_start_time_ = elapsed_;
      cartesian_peak_position_ = 0.0;
      cartesian_peak_rotation_ = 0.0;
      RCLCPP_INFO(
        get_node()->get_logger(),
        "Cartesian start | tool0 XYZ [%.4f, %.4f, %.4f] m | "
        "requested delta [%.3f, %.3f, %.3f] m",
        actual.p.x(), actual.p.y(), actual.p.z(),
        cartesian_delta_[0], cartesian_delta_[1], cartesian_delta_[2]);
    }

    const double t = elapsed_ - cartesian_start_time_;
    double duration = approach_active_ ? 7.0 : 8.0;
    if (approach_active_) {
      if (approach_stage_ == 2) {
        duration = 5.0;  // Initial 5 cm lift
      } else if (approach_stage_ == 3) {
        duration = 7.5;  // Vertical raise to transfer height (larger delta ~15 cm, gentler acceleration)
      } else if (approach_stage_ == 4) {
        duration = 10.0;  // Horizontal transfer across to storage (gentler acceleration to prevent slip)
      } else if (approach_stage_ == 5) {
        duration = 6.0;  // Vertical descent into storage bin
      } else if (approach_stage_ == 6) {
        duration = 5.0;  // Vertical raise out of storage (14 cm)
      } else if (approach_stage_ == 7) {
        duration = 8.0;  // Direct transfer back to HOME
      }
    }
    const double settling = approach_active_ ? 1.5 : 3.0;
    const double s = std::clamp(t / duration, 0.0, 1.0);

    const double blend =
      10.0 * std::pow(s, 3) - 15.0 * std::pow(s, 4) +
      6.0 * std::pow(s, 5);
    const double blend_velocity =
      (30.0 * s * s - 60.0 * s * s * s +
       30.0 * s * s * s * s) / duration;
    const double blend_acceleration =
      (60.0 * s - 180.0 * s * s + 120.0 * s * s * s) /
      (duration * duration);

    KDL::Frame desired = cartesian_start_;
    desired.M = KDL::Rotation::RotZ(cartesian_yaw_delta_ * blend) * desired.M;
    for (unsigned int i = 0; i < 3; ++i) {
      desired.p(i) += cartesian_delta_[i] * blend;
    }

    // KDL expresses this pose error in the chain's root frame.
    const KDL::Twist error = KDL::diff(actual, desired);

    Eigen::Matrix<double, 6, 1> velocity;
    for (size_t i = 0; i < 6; ++i) {
      velocity(i) = qdot_(i);
    }

    const Eigen::Matrix<double, 6, 6> jac = jacobian_.data;
    const Eigen::Matrix<double, 6, 1> measured_twist = jac * velocity;

    // Directional finite difference: Jdot along the measured joint velocity.
    const double epsilon = 0.0001;
    for (size_t i = 0; i < 6; ++i) {
      trial_q_(i) = q_(i) + epsilon * qdot_(i);
    }
    if (jac_solver_->JntToJac(trial_q_, trial_jacobian_) < 0) {
      return false;
    }

    const Eigen::Matrix<double, 6, 6> jac_dot =
      (trial_jacobian_.data - jacobian_.data) / epsilon;

    Eigen::Matrix<double, 6, 1> task_acceleration;
    for (size_t i = 0; i < 6; ++i) {
      const double desired_velocity =
        (i < 3 ? cartesian_delta_[i] : (i == 5 ? cartesian_yaw_delta_ : 0.0)) *
        blend_velocity;
      const double desired_acceleration =
        (i < 3 ? cartesian_delta_[i] : (i == 5 ? cartesian_yaw_delta_ : 0.0)) *
        blend_acceleration;

      task_acceleration(i) =
        desired_acceleration + 25.0 * error(i) +
        10.0 * (desired_velocity - measured_twist(i));
      if (approach_active_ && approach_stage_ >= 2) {
        // Reject the steady load error during the lift without changing pre-grasp tracking.
        const double bound = i < 3 ? 0.06 : 0.25;
        lift_integral_[i] = std::clamp(lift_integral_[i] + error(i) * dt, -bound, bound);
        task_acceleration(i) += 20.0 * lift_integral_[i];
      }
    }

    // Damped inverse limits amplification near singular configurations.
    const double damping = 0.01;
    Eigen::Matrix<double, 6, 6> system = jac * jac.transpose();
    system.diagonal().array() += damping * damping;

    const Eigen::Matrix<double, 6, 1> joint_acceleration =
      jac.transpose() * system.ldlt().solve(
        task_acceleration - jac_dot * velocity);

    if (!joint_acceleration.allFinite()) {
      return false;
    }

    for (size_t i = 0; i < 6; ++i) {
      acceleration[i] = std::clamp(joint_acceleration(i), -8.0, 8.0);
    }

    const double position_error = error.vel.Norm();
    const double rotation_error = error.rot.Norm();
    if (approach_active_ && (position_error > 0.04 || rotation_error > 0.12)) {
      RCLCPP_ERROR(get_node()->get_logger(), "APPROACH ABORTED: tracking %.1f mm / %.3f rad.",
        1000.0 * position_error, rotation_error);
      hold_here();
      for (size_t i = 0; i < 6; ++i) {acceleration[i] = -kd_[i] * qdot_(i);}
      return true;
    }
    cartesian_peak_position_ =
      std::max(cartesian_peak_position_, position_error);
    cartesian_peak_rotation_ =
      std::max(cartesian_peak_rotation_, rotation_error);

    if (approach_active_ && t >= duration + settling && !cartesian_reported_) {
      if (position_error > 0.008 || rotation_error > 0.04) {
        if (t > duration + 8.0) {
          RCLCPP_ERROR(
            get_node()->get_logger(),
            "%s ABORTED: convergence timeout, position error %.2f mm, orientation error %.4f rad.",
            approach_stage_ >= 3 ? "DEPOSIT" : (approach_stage_ == 2 ? "LIFT" : "APPROACH"),
            1000.0 * position_error, rotation_error);
          hold_here();
          for (size_t i = 0; i < 6; ++i) {acceleration[i] = -kd_[i] * qdot_(i);}
        }
        return true;
      }
      if (approach_stage_ == 0) {
        approach_stage_ = 1;
        cartesian_delta_ = {0.0, 0.0, approach_target_.z() - actual.p.z()};
        cartesian_started_ = false;
        RCLCPP_INFO(get_node()->get_logger(), "APPROACH: vertical descent to pregrasp height.");
        return true;
      }
      if (approach_stage_ == 3) {
        approach_stage_ = 4;
        cartesian_delta_ = {deposit_target_.x() - actual.p.x(),
          deposit_target_.y() - actual.p.y(), 0.0};
        cartesian_started_ = false;
        RCLCPP_INFO(get_node()->get_logger(), "DEPOSIT: transfer above storage.");
        return true;
      }
      if (approach_stage_ == 4) {
        approach_stage_ = 5;
        cartesian_delta_ = {0.0, 0.0, deposit_target_.z() - actual.p.z()};
        cartesian_started_ = false;
        RCLCPP_INFO(get_node()->get_logger(), "DEPOSIT: lower to release height.");
        return true;
      }
      if (approach_stage_ == 6) {
        approach_stage_ = 7;
        cartesian_delta_ = {home_cartesian_.p.x() - actual.p.x(),
          home_cartesian_.p.y() - actual.p.y(),
          home_cartesian_.p.z() - actual.p.z()};
        cartesian_yaw_delta_ = -home_yaw_delta_;
        cartesian_started_ = false;
        RCLCPP_INFO(get_node()->get_logger(), "RETREAT: return directly to HOME.");
        return true;
      }
      approach_finished_ = true;
      RCLCPP_INFO(
        get_node()->get_logger(), "%s COMPLETE: holding at target, error %.2f mm.",
        approach_stage_ >= 6 ? "RETREAT" : (approach_stage_ >= 3 ? "DEPOSIT" : (approach_stage_ == 2 ? "LIFT" : "APPROACH")),
        1000.0 * position_error);
    }
    if (t >= duration + settling && !cartesian_reported_) {
      cartesian_reported_ = true;

      const KDL::Vector displacement = actual.p - cartesian_start_.p;
      RCLCPP_INFO(
        get_node()->get_logger(),
        "CARTESIAN check | displacement [%.2f, %.2f, %.2f] mm | "
        "final position error %.3f mm | orientation error %.5f rad | "
        "peak position error %.3f mm | peak orientation error %.5f rad | "
        "saturated updates %zu",
        1000.0 * displacement.x(),
        1000.0 * displacement.y(),
        1000.0 * displacement.z(),
        1000.0 * position_error,
        rotation_error,
        1000.0 * cartesian_peak_position_,
        cartesian_peak_rotation_,
        saturated_updates_);
    }

    return true;
  }

  static double steady_seconds()
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void hold_here()
  {
    failure_pending_ = approach_active_;
    approach_active_ = false;
    cartesian_enabled_ = false;
    test_motion_ = false;
    for (size_t i = 0; i < 6; ++i) {reference_[i] = q_(i);}
  }

  int find_state(const std::string & name) const
  {
    for (size_t i = 0; i < state_interfaces_.size(); ++i) {
      if (state_interfaces_[i].get_name() == name) {
        return static_cast<int>(i);
      }
    }
    return -1;
  }

  int find_command(const std::string & name) const
  {
    for (size_t i = 0; i < command_interfaces_.size(); ++i) {
      if (command_interfaces_[i].get_name() == name) {
        return static_cast<int>(i);
      }
    }
    return -1;
  }

  void stop()
  {
    for (auto & interface : command_interfaces_) {
      interface.set_value(0.0);
    }
  }

  const std::array<std::string, 6> joints_{
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};

  std::array<int, 6> position_index_{};
  std::array<int, 6> velocity_index_{};
  std::array<int, 6> command_index_{};
  std::array<double, 6> reference_{};

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_subscription_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr abort_subscription_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr lift_subscription_;
  std::atomic<bool> lift_pending_{false};
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr deposit_subscription_;
  realtime_tools::RealtimeBuffer<std::array<double, 3>> deposit_buffer_;
  std::atomic<bool> deposit_pending_{false};
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr retreat_subscription_;
  std::atomic<bool> retreat_pending_{false};
  KDL::Vector deposit_target_;
  realtime_tools::RealtimeBuffer<std::array<double, 4>> target_buffer_;
  std::atomic<bool> home_ready_{false}, busy_{false}, pending_{false}, abort_{false};
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_subscription_;
  std::atomic<double> last_heartbeat_{0.0};
  bool approach_finished_{false};
  bool completion_sent_{false};
  bool failure_pending_{false};
  bool acceptance_sent_{false};
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Bool>> acceptance_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Bool>> completion_publisher_;
  bool approach_active_{false};
  int approach_stage_{0};
  KDL::Vector approach_target_;
  double approach_yaw_{0.0};
  double cartesian_yaw_delta_{0.0};
  bool test_motion_{false};
  double elapsed_{0.0};
  std::vector<double> kp_, kd_, limits_, home_;
  bool cartesian_enabled_{false};
  bool cartesian_started_{false};
  bool cartesian_reported_{false};
  double cartesian_start_time_{0.0};
  double cartesian_peak_position_{0.0};
  double cartesian_peak_rotation_{0.0};
  std::vector<double> cartesian_delta_;
  KDL::Frame cartesian_start_;
  KDL::Frame home_cartesian_{KDL::Frame::Identity()};
  double home_yaw_delta_{0.0};
  std::array<double, 6> lift_integral_{};
  KDL::JntArray trial_q_;
  KDL::Jacobian jacobian_, trial_jacobian_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;
  KDL::Chain chain_;
  bool reported_{false};
  double peak_tracking_error_{0.0};
  size_t saturated_updates_{0};
  KDL::JntArray q_, gravity_, qdot_, coriolis_;
  KDL::JntSpaceInertiaMatrix mass_;
  std::unique_ptr<KDL::ChainDynParam> dynamics_;
};

}  // namespace sample_library_arm_controller

PLUGINLIB_EXPORT_CLASS(
  sample_library_arm_controller::GravityHoldController,
  controller_interface::ControllerInterface)
