// Copyright 2026 zz990099
// SPDX-License-Identifier: Apache-2.0

#include "swerve_mppi_ros/nav2_controller.hpp"

#include <chrono>
#include <mutex>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav2_core/controller_exceptions.hpp>
#include <nav2_costmap_2d/costmap_filters/filter_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "swerve_mppi/controller.hpp"
#include "swerve_mppi/reference.hpp"
#include "swerve_mppi_ros/conversions.hpp"
#include "swerve_mppi_ros/costmap_critic.hpp"
#include "swerve_mppi_ros/ordered_goal_checker.hpp"

namespace swerve_mppi_ros
{
namespace
{
std::optional<GoalPoseTolerance> goal_pose_tolerance(nav2_core::GoalChecker * checker)
{
  if (!checker) {return std::nullopt;}
  geometry_msgs::msg::Pose pose_tolerance;
  geometry_msgs::msg::Twist velocity_tolerance;
  if (!checker->getTolerances(pose_tolerance, velocity_tolerance)) {return std::nullopt;}
  try {
    const auto planar = pose(pose_tolerance);
    const GoalPoseTolerance tolerance{std::min(planar.x, planar.y), planar.yaw};
    if (tolerance.valid()) {return tolerance;}
  } catch (const std::invalid_argument &) {
    // A checker may omit planar pose tolerances. Resume terminal tracking.
  }
  return std::nullopt;
}
}  // namespace
using Steady = std::chrono::steady_clock;
struct Nav2Controller::Runtime
{
  struct Timing
  {
    Steady::time_point begin = Steady::now(), locked, map, compute, retime, report;
  };
  std::mutex mutex;
  std::vector<std::uint8_t> grid;
  rclcpp_lifecycle::LifecycleNode::WeakPtr parent;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node() const
  {
    auto owner = parent.lock();
    if (!owner) {throw nav2_core::ControllerException("Nav2 parent node expired");}
    return owner;
  }
  std::string name, global_frame, body_frame, plan_frame;
  std::shared_ptr<tf2_ros::Buffer> tf;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap;
  Config config, baseline;
  Critics critics;
  std::shared_ptr<CostmapCritic> collision;
  std::unique_ptr<swerve_mppi::Controller> controller;
  PathHandler path;
  std::unique_ptr<ReferenceProfile> speed_reference;
  std::optional<double> previous_reference_speed;
  std::optional<ChassisFeedback> measured;
  std::optional<Velocity> published_request;
  std::optional<LongitudinalRequestSample> previous_longitudinal_request;
  double local_path_length = 3.0;
  double last_return_time = 0;
  std::optional<Steady::time_point> cancel_started;
  std::int64_t cancel_stamp = 0;
  double last_time = 0, frequency = 20, timeout = 0.25, transform_tolerance = 0.1;
  std::int64_t state_stamp = 0, feedback_stamp = 0, state_future_tolerance = 0;
  Steady::time_point state_wall{};
  bool active = false, map_enabled = true;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr prediction;
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics;
  rclcpp::Subscription<swerve_chassis_msgs::msg::ChassisState>::SharedPtr states;

  template<class T>
  T parameter(const std::string & key, T value)
  {
    const auto full = name + "." + key;
    if (!node()->has_parameter(full)) {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.read_only = true;
      node()->declare_parameter<T>(full, value, descriptor);
    }
    return node()->get_parameter(full).get_value<T>();
  }
  void parameters()
  {
    auto number = [&](const char * key, double & value) {value = parameter<double>(key, value);};
    number("wheelbase", config.geometry.wheelbase);
    number("track_width", config.geometry.track_width);
    number("wheel_radius", config.geometry.radius);
    number("max_speed", config.max_speed);
    number("max_yaw_rate", config.max_yaw_rate);
    number("physical_linear_speed", config.limits.linear_speed);
    number("physical_angular_speed", config.limits.angular_speed);
    number("linear_accel", config.limits.linear_acceleration);
    number("angular_accel", config.limits.angular_acceleration);
    number("max_wheel_speed", config.limits.wheel_speed);
    number("wheel_accel", config.limits.wheel_acceleration);
    number("steer_rate", config.limits.steering_rate);
    number("steer_limit", config.limits.steering);
    number("steering_tracking_tolerance", config.limits.tracking_tolerance);
    number("stopped_wheel_speed", config.limits.stopped_speed);
    number("max_residual", config.max_residual);
    number("position_scale", config.position_scale);
    number("heading_scale", config.heading_scale);
    number("path_corridor", config.path_corridor);
    number("goal_heading_activation_distance", config.goal_heading_activation_distance);
    number("geometric_heading_weight", config.geometric_heading_weight);
    number("geometric_heading_scale", config.geometric_heading_scale);
    number("geometric_heading_window", config.geometric_heading_window);
    number("geometric_heading_turn_scale", config.geometric_heading_turn_scale);
    config.geometric_heading_allow_reverse =
      parameter<bool>("geometric_heading_allow_reverse", config.geometric_heading_allow_reverse);
    number("cross_gain", config.cross_gain);
    number("model_dt", config.model_dt);
    number("integration_dt", config.integration_dt);
    number("steering_time_constant", config.steering_time_constant);
    number("noise_linear", config.noise_linear);
    number("noise_angular", config.noise_angular);
    number("noise_correlation", config.noise_correlation);
    number("temperature", config.temperature);
    local_path_length = parameter<double>("local_path_length", 3.0);
    if (!std::isfinite(local_path_length) || local_path_length <= 0) {
      throw std::invalid_argument("local_path_length must be finite and positive");
    }
    number("approach_distance", config.approach_distance);
    number("approach_gain", config.approach_gain);
    auto size = [&](const char * key, std::size_t & value) {
        auto v = parameter<int>(key, static_cast<int>(value));
        if (v < 1) {throw std::invalid_argument(key);}
        value = static_cast<std::size_t>(v);
      };
    size("horizon", config.horizon);
    size("samples", config.samples);
    size("iterations", config.iterations);
    config.seed = static_cast<std::uint32_t>(parameter<int>("seed", 42));
    if (node()->has_parameter("controller_frequency")) {
      node()->get_parameter("controller_frequency", frequency);
    }
    number("state_timeout", timeout);
    state_future_tolerance = duration_ns(parameter<double>("state_future_tolerance", .01));
    number("transform_tolerance", transform_tolerance);
    if (
      !std::isfinite(frequency) || frequency < 1 || frequency > 100 || !std::isfinite(timeout) ||
      timeout <= 0 || !std::isfinite(transform_tolerance) || transform_tolerance < 0)
    {
      throw std::invalid_argument("invalid timing parameters");
    }
    TrackingWeights weights;
    number("path_distance_weight", weights.path_distance);
    number("progress_weight", weights.progress);
    number("goal_position_weight", weights.goal_position);
    number("goal_heading_weight", weights.goal_heading);
    number("alignment_heading_weight", weights.alignment_heading);
    number("effort_weight", weights.effort);
    number("smoothness_weight", weights.smoothness);
    number("longitudinal_jerk_weight", weights.longitudinal_jerk);
    number("steering_change_weight", weights.steering_change);
    number("consistency_weight", weights.consistency);
    number("reference_velocity_weight", weights.reference_velocity);
    number("presteering_alignment_weight", weights.presteering_alignment);
    critics = tracking_critics(weights);
    map_enabled = parameter<bool>("use_costmap", true);
    double weight = parameter<double>("costmap_weight", 5);
    bool unknown = parameter<bool>("unknown_is_obstacle", true);
    if (map_enabled) {
      collision = std::make_shared<CostmapCritic>(weight, unknown);
      critics.push_back(collision);
    }
    baseline = config;
    controller = std::make_unique<swerve_mppi::Controller>(config, critics);
  }
  geometry_msgs::msg::TransformStamped lookup(
    const std::string & target, const std::string & source)
  {
    try {
      return tf->lookupTransform(
        target, source, tf2::TimePointZero, tf2::durationFromSec(transform_tolerance));
    } catch (const tf2::TransformException & e) {
      throw nav2_core::ControllerTFError(e.what());
    }
  }
  geometry_msgs::msg::PoseStamped transform(
    geometry_msgs::msg::PoseStamped source, const std::string & frame)
  {
    if (source.header.frame_id.empty()) {throw nav2_core::ControllerTFError("missing pose frame");}
    if (source.header.frame_id == frame) {return source;}
    geometry_msgs::msg::PoseStamped out;
    tf2::doTransform(source, out, lookup(frame, source.header.frame_id));
    return out;
  }
  void stop()
  {
    cancel_started.reset();
    if (controller) {controller->reset();}
    published_request.reset();
    previous_reference_speed.reset();
    previous_longitudinal_request.reset();
    last_time = 0;
    last_return_time = 0;
  }
  void report(const Result & result, const Timing & t)
  {
    if (prediction->get_subscription_count()) {
      nav_msgs::msg::Path msg;
      msg.header.stamp = node()->now();
      msg.header.frame_id = global_frame;
      for (auto p : result.prediction) {
        geometry_msgs::msg::PoseStamped item;
        item.header = msg.header;
        item.pose = pose_message(p);
        msg.poses.push_back(item);
      }
      prediction->publish(msg);
    }
    diagnostic_msgs::msg::DiagnosticArray msg;
    msg.header.stamp = node()->now();
    diagnostic_msgs::msg::DiagnosticStatus item;
    item.name = node()->get_fully_qualified_name() + std::string("/") + name;
    item.hardware_id = "swerve";
    item.level = result.status == Status::Ok ? item.OK : item.WARN;
    item.message = "continuous tracking";
    auto ms = [](Steady::time_point a, Steady::time_point b) {
        return std::to_string(std::chrono::duration<double, std::milli>(b - a).count());
      };
    for (const auto & p : std::vector<std::pair<std::string, std::string>>{
        {"compute_ms", std::to_string(result.compute_ms)},
        {"lock_wait_ms", ms(t.begin, t.locked)},
        {"prepare_ms", ms(t.locked, t.map)},
        {"costmap_ms", ms(t.map, t.compute)},
        {"optimize_ms", ms(t.compute, t.retime)},
        {"retime_ms", ms(t.retime, t.report)},
        {"to_report_ms", ms(t.begin, t.report)},
        {"geometric_heading", std::to_string(result.geometric_heading)},
        {"geometric_heading_strength", std::to_string(result.geometric_heading_strength)},
        {"cost", std::to_string(result.cost)},
        {"evaluated", std::to_string(result.evaluated)},
        {"invalid_state", std::to_string(result.diagnostics.invalid_state)},
        {"invalid_input", std::to_string(result.diagnostics.invalid_input)},
        {"invalid_control", std::to_string(result.diagnostics.invalid_control)},
        {"actuator_residual", std::to_string(result.diagnostics.actuator_residual)},
        {"generator_error", std::to_string(result.diagnostics.generator_error)},
        {"critic_rejected", std::to_string(result.diagnostics.critic_rejected)},
        {"collision_rejected", std::to_string(result.diagnostics.collision_rejected)},
        {"critic_errors", std::to_string(result.diagnostics.critic_errors)},
        {"controller_errors", std::to_string(result.diagnostics.controller_errors)},
        {"braking_selected", std::to_string(result.braking_selected)},
        {"presteering", std::to_string(result.presteering)},
        {"reference_speed", std::to_string(result.reference_speed)},
        {"effective_samples", std::to_string(result.effective_samples)}})
    {
      diagnostic_msgs::msg::KeyValue value;
      value.key = p.first;
      value.value = p.second;
      item.values.push_back(value);
    }
    auto add = [&](const std::string & key, double number) {
        diagnostic_msgs::msg::KeyValue value;
        value.key = key;
        value.value = std::to_string(number);
        item.values.push_back(value);
      };
    add("noise_scale", result.noise_scale);
    add("reorientation_active", result.reorientation_active);
    add("reference_limit", result.reference_limit);
    add("branch_distance", result.branch_distance);
    add("branch_phase", result.branch_phase);
    add("completed_transition", result.completed_transition);
    add("route_section", path.section());
    add("route_rotating", path.rotating());
    add("remaining_path_m", path.remaining());
    for (std::size_t i = 0; i < result.candidates.size(); ++i) {
      const std::string prefix =
        std::array<std::string, 6>{"mean", "fresh", "brake", "slow", "recovery", "selected"}[i] +
      "_";
      const auto & d = result.candidates[i];
      add(prefix + "valid", d.valid);
      add(prefix + "cost", d.total);
      add(prefix + "path", d.tracking.path);
      add(prefix + "heading", d.tracking.heading);
      add(prefix + "velocity", d.tracking.velocity);
      add(prefix + "alignment", d.tracking.alignment);
      add(prefix + "effort", d.tracking.effort);
      add(prefix + "longitudinal_jerk", d.tracking.longitudinal_jerk);
      add(prefix + "progress", d.tracking.progress);
      add(prefix + "goal", d.tracking.goal);
    }
    msg.status.push_back(item);
    diagnostics->publish(msg);
  }
};
Nav2Controller::Nav2Controller()
: runtime_(std::make_unique<Runtime>()) {}
Nav2Controller::~Nav2Controller() = default;
void Nav2Controller::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap)
{
  auto & r = *runtime_;
  std::lock_guard<std::mutex> lock(r.mutex);
  r.parent = parent;
  if (parent.expired() || !tf || !costmap) {throw std::invalid_argument("missing Nav2 resources");}
  r.name = std::move(name);
  r.tf = std::move(tf);
  r.costmap = std::move(costmap);
  r.global_frame = r.costmap->getGlobalFrameID();
  r.body_frame = r.costmap->getBaseFrameID();
  r.parameters();
  r.prediction = r.node()->create_publisher<nav_msgs::msg::Path>(r.name + "/prediction", 1);
  r.diagnostics =
    r.node()->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(r.name + "/diagnostics", 1);
  r.states = r.node()->create_subscription<swerve_chassis_msgs::msg::ChassisState>(
    r.parameter<std::string>("state_topic", "chassis_controller/state"), rclcpp::SensorDataQoS(),
    [&r](const swerve_chassis_msgs::msg::ChassisState & msg) {
      std::lock_guard<std::mutex> guard(r.mutex);
      if (msg.header.frame_id != r.body_frame) {return;}
      try {
        auto f = feedback(msg, r.config);
        const auto stamp = stamp_ns(msg.header.stamp);
        const auto feedback_time = stamp_ns(msg.feedback_stamp);
        const auto clock = r.node()->now();
        const auto now = clock.nanoseconds();
        if (r.last_time > 0 && clock.seconds() < r.last_time) {
          r.measured.reset();
          r.stop();
        }
        // A clock/state delivery skew must not erase a still-fresh validated
        // snapshot. Reject the future sample; normal control-time age checks
        // still expire the retained state and detect actual clock rewinds.
        if (
          stamp - now > r.state_future_tolerance ||
          feedback_time - now > r.state_future_tolerance)
        {
          // A reported fault must still stop control.
          if (f.fault) {r.measured.reset();}
          return;
        }
        if (r.measured && stamp <= r.state_stamp) {return;}
        r.measured = f;
        r.state_stamp = stamp;
        r.feedback_stamp = feedback_time;
        r.state_wall = Steady::now();
      } catch (const std::invalid_argument & e) {
        RCLCPP_WARN(r.node()->get_logger(), "Rejected chassis snapshot: %s", e.what());
        r.measured.reset();
      }
    });
}
void Nav2Controller::activate()
{
  auto & r = *runtime_;
  std::lock_guard<std::mutex> lock(r.mutex);
  r.prediction->on_activate();
  r.diagnostics->on_activate();
  r.active = true;
  r.stop();
}
void Nav2Controller::deactivate()
{
  auto & r = *runtime_;
  std::lock_guard<std::mutex> lock(r.mutex);
  r.stop();
  r.active = false;
  r.prediction->on_deactivate();
  r.diagnostics->on_deactivate();
}
void Nav2Controller::cleanup()
{
  auto & r = *runtime_;
  std::lock_guard<std::mutex> lock(r.mutex);
  r.stop();
  r.active = false;
  r.states.reset();
  r.prediction.reset();
  r.diagnostics.reset();
  r.controller.reset();
  r.critics.clear();
  r.measured.reset();
  r.path = PathHandler{};
  r.speed_reference.reset();
  r.tf.reset();
  r.costmap.reset();
  r.grid = {};
  r.parent.reset();
}
void Nav2Controller::setPlan(const nav_msgs::msg::Path & message)
{
  auto & r = *runtime_;
  std::lock_guard<std::mutex> lock(r.mutex);
  r.cancel_started.reset();
  if (r.controller) {r.controller->reset();}
  r.previous_reference_speed.reset();
  r.previous_longitudinal_request.reset();
  r.path = PathHandler{};
  r.speed_reference.reset();
  try {
    if (message.header.frame_id.empty()) {throw std::invalid_argument("path frame is missing");}
    std::vector<Pose> candidate;
    for (const auto & p : message.poses) {
      if (!p.header.frame_id.empty() && p.header.frame_id != message.header.frame_id) {
        throw std::invalid_argument("mixed path frames");
      }
      candidate.push_back(pose(p.pose));
    }
    r.path.set(std::move(candidate));
    r.speed_reference = std::make_unique<ReferenceProfile>(r.path.section_points(), r.config);
    r.plan_frame = message.header.frame_id;
  } catch (const std::exception & e) {
    r.path = PathHandler{};
    throw nav2_core::InvalidPath(e.what());
  }
}
geometry_msgs::msg::TwistStamped Nav2Controller::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & current, const geometry_msgs::msg::Twist & speed,
  nav2_core::GoalChecker * goal_checker)
{
  auto & r = *runtime_;
  Runtime::Timing timing;
  std::lock_guard<std::mutex> lock(r.mutex);
  timing.locked = Steady::now();
  auto ordered = dynamic_cast<OrderedGoalChecker *>(goal_checker);
  try {
    if (!r.active || !r.controller) {throw nav2_core::ControllerException("MPPI is inactive");}
    if (r.cancel_started) {
      if (ordered) {ordered->setReady(false);}
      geometry_msgs::msg::TwistStamped stop;
      stop.header.stamp = r.node()->now();
      stop.header.frame_id = r.body_frame;
      return stop;
    }
    if (r.path.empty()) {throw nav2_core::InvalidPath("no path");}
    const auto control_stamp = r.node()->now();
    const double now = control_stamp.seconds();
    const double dt = r.last_time > 0 ? now - r.last_time : 1 / r.frequency;
    r.last_time = now;
    if (dt <= 0 || dt > 1) {throw nav2_core::NoValidControl("control clock discontinuity");}
    if (!r.measured) {throw nav2_core::NoValidControl("chassis state is missing");}
    if (!r.measured->feedback_valid) {
      throw nav2_core::NoValidControl("chassis reports invalid feedback");
    }
    const auto feedback_age_ns = control_stamp.nanoseconds() - r.feedback_stamp;
    const auto state_age_ns = control_stamp.nanoseconds() - r.state_stamp;
    const double feedback_age = feedback_age_ns * 1e-9;
    const double state_age = state_age_ns * 1e-9;
    const double receipt_age = std::chrono::duration<double>(Steady::now() - r.state_wall).count();
    if (
      feedback_age_ns < -r.state_future_tolerance || feedback_age > r.timeout ||
      state_age_ns < -r.state_future_tolerance || state_age > r.timeout || receipt_age > r.timeout)
    {
      throw nav2_core::NoValidControl(
        "chassis state age is out of range (feedback/state/receipt s: " +
        std::to_string(feedback_age) + "/" + std::to_string(state_age) + "/" +
        std::to_string(receipt_age) + ")");
    }
    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = control_stamp;
    out.header.frame_id = r.body_frame;
    if (r.measured->fault) {
      if (ordered) {ordered->setReady(false);}
      r.controller->reset();
      r.published_request.reset();
      r.previous_reference_speed.reset();
      r.previous_longitudinal_request.reset();
      return out;
    }
    Input input;
    input.state = r.measured->state;
    // Feedback may still describe an older accepted command. Slew the next
    // published request from our actual previous output, while retaining the
    // measured generator snapshot as the actuator prediction initial state.
    if (r.published_request) {input.state.requested = *r.published_request;}
    input.previous_longitudinal_request = r.previous_longitudinal_request;
    input.state.pose = pose(r.transform(current, r.global_frame).pose);
    (void)velocity(speed);  // Validate Nav2 velocity; wheel feedback anchors actuator prediction.
    input.dt = dt;
    bool preview_reaches_goal = false;
    const auto plan_pose = pose(r.transform(current, r.plan_frame).pose);
    const auto local =
      r.path.local(plan_pose, r.local_path_length, input.state.velocity, &preview_reaches_goal);
    input.speed_preview = {
      r.speed_reference.get(), r.path.progress_arc(), r.previous_reference_speed};
    // A single TF snapshot keeps all local waypoints and goals in the same frame.
    std::optional<geometry_msgs::msg::TransformStamped> plan_tf;
    if (r.plan_frame != r.global_frame) {plan_tf = r.lookup(r.global_frame, r.plan_frame);}
    auto transform_path_pose = [&](Pose p) {
        if (!plan_tf) {return p;}
        geometry_msgs::msg::Pose transformed;
        tf2::doTransform(pose_message(p), transformed, *plan_tf);
        return pose(transformed);
      };
    input.path.reserve(local.size());
    for (auto p : local) {
      input.path.push_back(transform_path_pose(p));
    }
    input.goal = transform_path_pose(r.path.tracking_goal());
    input.goal_active = r.path.tracking_goal_active(r.config.approach_distance);
    input.preview_reaches_goal = preview_reaches_goal;
    if (input.goal_active && input.reaches_goal()) {
      const auto tolerance = goal_pose_tolerance(goal_checker);
      input.allow_terminal_hold = tolerance.has_value();
      if (tolerance) {
        if (ordered) {
          input.goal_tolerance = *tolerance;
        } else {
          input.goal_tolerance.position =
            std::min(input.goal_tolerance.position, tolerance->position);
          input.goal_tolerance.yaw = std::min(input.goal_tolerance.yaw, tolerance->yaw);
        }
      }
    }
    timing.map = Steady::now();
    if (r.map_enabled) {
      std::vector<CostmapCritic::Point> footprint;
      for (const auto & p : r.costmap->getRobotFootprint()) {
        footprint.push_back({p.x, p.y});
      }
      r.collision->set_footprint(std::move(footprint));
      auto map = r.costmap->getCostmap();
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*map->getMutex());
      const auto width = map->getSizeInCellsX(), height = map->getSizeInCellsY();
      const auto count = static_cast<std::size_t>(width) * height;
      if (!count) {throw nav2_core::NoValidControl("empty local costmap");}
      r.grid.assign(map->getCharMap(), map->getCharMap() + count);
      input.map = {r.grid.data(), width, height, map->getResolution(), map->getOriginX(),
        map->getOriginY()};
    }
    timing.compute = Steady::now();
    auto result = r.controller->compute(input);
    timing.retime = Steady::now();
    if (result.completed_transition) {
      r.path.recover(plan_pose);
    }
    if (r.published_request && result.status == Status::Ok) {
      const double available = command_interval(
        r.node()->now().seconds(), r.last_return_time, *r.published_request, *r.measured);
      if (available < input.dt && !r.controller->retime(input, available, result)) {
        throw nav2_core::NoValidControl("retimed MPPI request failed validation");
      }
    }
    timing.report = Steady::now();
    r.report(result, timing);
    if (result.status != Status::Ok) {
      throw nav2_core::NoValidControl("MPPI found no usable control");
    }
    out.twist = twist(result.command.velocity);
    if (ordered) {
      ordered->setReady(
        input.reaches_goal() && r.path.goal_active(r.config.approach_distance) &&
          std::hypot(result.command.velocity.vx, result.command.velocity.vy) < 1e-4 &&
          std::abs(result.command.velocity.wz) < 1e-4,
        transform_path_pose(r.path.goal()));
    }
    out.header.stamp = r.node()->now();
    const double publication = seconds(out.header.stamp);
    r.previous_longitudinal_request = longitudinal_request_sample(
      input.previous_longitudinal_request, result.longitudinal_request_speed,
      publication - r.last_return_time);
    r.published_request = result.command.velocity;
    r.previous_reference_speed =
      result.motion_reference ? std::nullopt : std::optional{result.reference_speed};
    r.last_return_time = publication;
    return out;
  } catch (const nav2_core::ControllerException &) {
    if (ordered) {ordered->setReady(false);}
    r.stop();
    throw;
  } catch (const std::exception & e) {
    if (ordered) {ordered->setReady(false);}
    r.stop();
    throw nav2_core::NoValidControl(e.what());
  }
}
void Nav2Controller::setSpeedLimit(const double & limit, const bool & percentage)
{
  auto & r = *runtime_;
  std::lock_guard<std::mutex> lock(r.mutex);
  if (!std::isfinite(limit) || limit < 0 || (percentage && limit > 100)) {
    throw nav2_core::ControllerException("invalid Nav2 speed limit");
  }
  r.config = r.baseline;
  if (limit != nav2_costmap_2d::NO_SPEED_LIMIT) {
    r.config.max_speed =
      std::min(r.baseline.max_speed, percentage ? r.baseline.max_speed * limit / 100 : limit);
  }
  if (r.controller) {r.controller = std::make_unique<swerve_mppi::Controller>(r.config, r.critics);}
  if (!r.path.empty()) {
    r.speed_reference = std::make_unique<ReferenceProfile>(r.path.section_points(), r.config);
  }
}
bool Nav2Controller::cancel()
{
  auto & r = *runtime_;
  std::lock_guard<std::mutex> lock(r.mutex);
  if (!r.active || !r.controller || r.path.empty()) {return true;}
  const auto now = Steady::now();
  const auto stamp = r.node()->now().nanoseconds();
  const bool initial = !r.cancel_started;
  if (initial) {
    // Jazzy continues calling computeVelocityCommands while cancellation
    // is pending. Refresh zero requests until measured braking finishes.
    r.cancel_started = now;
    r.cancel_stamp = stamp;
  }
  const auto & measured = r.measured;
  const auto feedback_stamp = r.feedback_stamp;
  const auto receipt = r.state_wall;
  const auto age = stamp - feedback_stamp;
  bool stopped = measured && measured->feedback_valid && !measured->fault &&
    (initial || feedback_stamp > r.cancel_stamp) && age >= -r.state_future_tolerance &&
    age * 1e-9 <= r.timeout && std::chrono::duration<double>(now - receipt).count() <= r.timeout;
  if (stopped) {
    for (double speed : measured->state.wheel_speeds) {
      stopped &= std::abs(speed) < r.config.limits.stopped_speed;
    }
  }
  if (!stopped && now - *r.cancel_started < std::chrono::seconds(3)) {return false;}
  r.stop();
  r.path = PathHandler{};
  r.speed_reference.reset();
  if (!stopped) {throw nav2_core::ControllerException("cancellation braking timed out");}
  return true;
}
void Nav2Controller::reset()
{
  auto & r = *runtime_;
  std::lock_guard<std::mutex> lock(r.mutex);
  r.stop();
  r.path = PathHandler{};
  r.speed_reference.reset();
}
}  // namespace swerve_mppi_ros
PLUGINLIB_EXPORT_CLASS(swerve_mppi_ros::Nav2Controller, nav2_core::Controller)
