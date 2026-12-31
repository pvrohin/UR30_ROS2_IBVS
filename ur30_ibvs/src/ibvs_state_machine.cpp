#include "ur30_ibvs/ibvs_state_machine.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iterator>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc.hpp>

#include <visp3/core/vpCameraParameters.h>
#include <visp3/visual_features/vpFeatureLine.h>

#ifdef ENABLE_VISP_NAMESPACE
using namespace VISP_NAMESPACE_NAME;
#endif

namespace ur30_ibvs
{
namespace
{
std::string seconds(double s)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.1f s", s);
  return text;
}

template<typename... Args>
std::string format(const char * fmt, Args... args)
{
  char text[200];
  std::snprintf(text, sizeof(text), fmt, args...);
  return text;
}

const cv::Scalar kGreen(0, 220, 0);
const cv::Scalar kRed(0, 0, 255);
const cv::Scalar kCyan(255, 255, 0);
const cv::Scalar kYellow(0, 220, 255);

// On a leg, the edge behind the camera is used for seeds once the camera has moved this far
// from where the leg began (before that, behind it is the previous side of the part).
constexpr double kAheadSeedDistance = 0.10;

void label(cv::Mat & image, const std::string & text, int row)
{
  const cv::Point at(20, 40 + 34 * row);
  cv::putText(image, text, at, cv::FONT_HERSHEY_SIMPLEX, 0.9, cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
  cv::putText(
    image, text, at, cv::FONT_HERSHEY_SIMPLEX, 0.9, cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
}

// Draw ViSP's line  i cos(theta) + j sin(theta) = rho  (i = row, j = column) across the image.
void drawPixelLine(cv::Mat & image, double rho, double theta, const cv::Scalar & color)
{
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  const double w = image.cols;
  const auto at = [](double x, double y) {return cv::Point(cvRound(x), cvRound(y));};
  if (std::abs(c) > 1e-6) {
    cv::line(image, at(0.0, rho / c), at(w, (rho - w * s) / c), color, 2, cv::LINE_AA);
  } else {
    cv::line(image, at(rho / s, 0.0), at(rho / s, image.rows), color, 2, cv::LINE_AA);
  }
}
}  // namespace

const char * toString(State state)
{
  switch (state) {
    case State::WAIT_READY: return "WAIT_READY";
    case State::IDLE: return "IDLE";
    case State::RESETTING: return "RESETTING";
    case State::GO_TO_SURVEY: return "GO_TO_SURVEY";
    case State::SEARCH: return "SEARCH";
    case State::SWITCH_CONTROL: return "SWITCH_CONTROL";
    case State::APPROACH: return "APPROACH";
    case State::SERVO: return "SERVO";
    case State::DISPENSE: return "DISPENSE";
    case State::DONE: return "DONE";
    case State::FAILED: return "FAILED";
  }
  return "UNKNOWN";
}

IbvsStateMachine::Params IbvsStateMachine::loadParams()
{
  const auto str = [this](const char * n, const char * d) {
      return declare_parameter<std::string>(n, d);
    };
  const auto num = [this](const char * n, double d) {return declare_parameter<double>(n, d);};
  const auto integer = [this](const char * n, int d) {return declare_parameter<int>(n, d);};

  Params p;
  p.image_topic = str("image_topic", "/camera/color/image_raw");
  p.camera_info_topic = str("camera_info_topic", "/camera/color/camera_info");
  p.twist_topic = str("twist_topic", "/servo_node/delta_twist_cmds");
  p.world_frame = str("world_frame", "world");
  p.command_frame = str("command_frame", "tool0");
  p.camera_frame = str("camera_frame", "camera_color_optical_frame");
  p.jtc_action = str("jtc_action", "/joint_trajectory_controller/follow_joint_trajectory");
  p.position_controller = str("position_controller", "joint_trajectory_controller");
  p.velocity_controller = str("velocity_controller", "forward_velocity_controller");
  p.joint_names = declare_parameter<std::vector<std::string>>(
    "joint_names", {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint",
      "wrist_2_joint", "wrist_3_joint"});
  p.survey_joint_positions = declare_parameter<std::vector<double>>(
    "survey_joint_positions", {-0.2619, -1.3611, 0.9311, -1.1408, -1.5708, -0.2619});
  p.survey_duration_sec = num("survey_duration_sec", 6.0);
  p.control_rate_hz = num("control_rate_hz", 50.0);
  p.stale_command_sec = num("stale_command_sec", 0.25);
  p.start_delay_sec = num("start_delay_sec", 5.0);
  p.auto_start = declare_parameter<bool>("auto_start", false);
  p.site_configured = declare_parameter<bool>("site_configured", true);
  p.survey_limits.min_duration_sec = p.survey_duration_sec;
  p.survey_limits.max_joint_speed = num("survey_max_joint_speed", 0.5);
  p.survey_limits.max_joint_distance = num("survey_max_joint_distance", 6.3);
  p.robot_program_topic = str("robot_program_topic", "");
  p.joint_states_topic = str("joint_states_topic", "/joint_states");

  p.panel_length = num("panel_length", 0.9);
  p.panel_width = num("panel_width", 0.55);
  p.panel_top_height = num("panel_top_height", 0.805);
  p.detector.panel_length = p.panel_length;
  p.detector.panel_width = p.panel_width;
  p.detector.dark_threshold = integer("dark_threshold", 150);
  p.detector.min_area_fraction = num("min_area_fraction", 0.35);
  p.detector.max_area_fraction = num("max_area_fraction", 0.85);
  p.detector.min_rectangularity = num("min_rectangularity", 0.85);
  p.detector.aspect_tolerance = num("aspect_tolerance", 0.2);
  p.detector.max_reprojection_px = num("max_reprojection_px", 3.0);
  p.detector.expected_x_axis_angle_deg = num("expected_x_axis_angle_deg", 0.0);
  p.consecutive_detections = integer("consecutive_detections", 10);
  p.search_timeout_sec = num("search_timeout_sec", 30.0);
  p.depth_consistency_m = num("depth_consistency_m", 0.03);
  p.size_tolerance_m = num("size_tolerance_m", 0.03);

  p.follow_edge_sign = num("follow_edge_sign", 1.0);
  p.servo_standoff = num("servo_standoff", 0.20);
  p.approach_kp = num("approach_kp", 1.0);
  p.approach_max_speed = num("approach_max_speed", 0.05);
  p.approach_max_rot_speed = num("approach_max_rot_speed", 0.1);
  p.approach_tolerance = num("approach_tolerance", 0.01);
  p.approach_rot_tolerance = num("approach_rot_tolerance", 0.03);
  p.approach_timeout_sec = num("approach_timeout_sec", 90.0);

  p.servo_lambda = num("servo_lambda", 0.6);
  p.desired_rho = num("desired_rho", 0.0);
  p.standoff_kp = num("standoff_kp", 1.0);
  p.standoff_max_speed = num("standoff_max_speed", 0.03);
  p.slide_speed = num("slide_speed", 0.0);
  p.converged_threshold = num("converged_threshold", 0.005);
  p.edge_lost_timeout_sec = num("edge_lost_timeout_sec", 2.0);
  p.image_timeout_sec = num("image_timeout_sec", 2.0);

  p.dispense_enabled = declare_parameter<bool>("dispense_enabled", false);
  p.dispense_speed = num("dispense_speed", 0.03);
  p.corner.dark_threshold = p.detector.dark_threshold;
  p.corner.strip_offset_px = num("corner_strip_offset_px", 10.0);
  p.corner.bright_run_px = integer("corner_bright_run_px", 6);
  p.corner_tolerance_px = num("corner_tolerance_px", 6.0);
  p.corner_confirm_frames = integer("corner_confirm_frames", 2);
  p.corner_pause_sec = num("corner_pause_sec", 0.5);
  p.corner_min_leg_distance = num("corner_min_leg_distance", 0.08);
  p.dispense_min_tracked_fraction = num("dispense_min_tracked_fraction", 0.3);
  p.dispense_lambda = num("dispense_lambda", 1.5);

  p.edge.range = static_cast<unsigned int>(integer("me_range", 10));
  p.edge.sample_step = num("me_sample_step", 5.0);
  p.edge.threshold = num("me_threshold", 20.0);
  p.edge.snap_radius = num("edge_snap_radius", 50.0);
  p.edge.min_tracked_fraction = num("edge_min_tracked_fraction", 0.5);
  return p;
}

IbvsStateMachine::IbvsStateMachine()
: Node("ibvs_state_machine"), params_(loadParams()),
  supervisor_(params_.image_timeout_sec, params_.edge_lost_timeout_sec)
{
  detector_ = std::make_unique<PanelDetector>(params_.detector);
  tracker_ = std::make_unique<EdgeTracker>(params_.edge);
  IbvsControllerParams controller_params;
  controller_params.lambda = params_.servo_lambda;
  controller_params.desired_rho = params_.desired_rho;
  controller_ = std::make_unique<IbvsController>(controller_params);
  corner_finder_ = std::make_unique<CornerFinder>(params_.corner);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    params_.camera_info_topic, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {onCameraInfo(msg);});
  // Reliable, not SensorDataQoS: a 1280x720 frame is about 2.7 MB, far larger than DDS's default
  // socket buffer, and a best-effort reader drops the whole frame when any fragment is lost.
  // Measured on the Gemini 335Lg: best effort received 3 Hz, reliable 30 Hz. Depth 1 keeps
  // only the newest frame. Both the camera driver and the Gazebo bridge publish reliable.
  image_sub_ = create_subscription<sensor_msgs::msg::Image>(
    params_.image_topic, rclcpp::QoS(1).reliable(),
    [this](const sensor_msgs::msg::Image::ConstSharedPtr msg) {onImage(msg);});
  joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    params_.joint_states_topic, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState::ConstSharedPtr msg) {joint_state_ = msg;});
  if (!params_.robot_program_topic.empty()) {
    // Transient local, like the driver's publisher: the flag is latched, so a node started
    // later still gets it. Until one arrives the state is unknown, and the arm does not start.
    program_running_sub_ = create_subscription<std_msgs::msg::Bool>(
      params_.robot_program_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Bool::ConstSharedPtr msg) {program_running_ = msg->data;});
  }
  twist_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(params_.twist_topic, 10);
  state_pub_ = create_publisher<std_msgs::msg::String>("~/state", rclcpp::QoS(1).transient_local());
  debug_pub_ = create_publisher<sensor_msgs::msg::Image>("~/debug_image", 1);

  jtc_client_ = rclcpp_action::create_client<FollowJointTrajectory>(this, params_.jtc_action);
  switch_client_ = create_client<SwitchController>("/controller_manager/switch_controller");
  servo_type_client_ = create_client<ServoCommandType>("/servo_node/switch_command_type");
  start_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/start",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {onStart(request, response);});

  timer_ = create_timer(
    std::chrono::duration<double>(1.0 / params_.control_rate_hz), [this]() {onTimer();});

  transitionTo(State::WAIT_READY);
}

void IbvsStateMachine::onCameraInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
{
  const auto & k = msg->k;
  K_ = cv::Matx33d(k[0], k[1], k[2], k[3], k[4], k[5], k[6], k[7], k[8]);
}

void IbvsStateMachine::onImage(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  supervisor_.onImage(now().seconds());
  image_header_ = msg->header;
  if (!K_ || (state_ != State::SEARCH && state_ != State::SERVO && state_ != State::DISPENSE)) {
    return;
  }
  cv_bridge::CvImageConstPtr image;
  try {
    image = cv_bridge::toCvShare(msg, "bgr8");
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "cv_bridge: %s", e.what());
    return;
  }
  const auto started = std::chrono::steady_clock::now();
  if (state_ == State::SEARCH) {
    handleSearch(image->image);
  } else if (state_ == State::DISPENSE) {
    handleDispense(image->image);
  } else {
    handleServo(image->image);
  }
  logImageTiming(
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count());
}

void IbvsStateMachine::logImageTiming(double processing_ms)
{
  // Image processing shares a thread with the twist timer, and Servo drops twists older than
  // 0.1 s, so frames approaching that long stall the arm. Wall time: this measures the computer.
  image_timing_.add(processing_ms);
  const auto wall_now = std::chrono::steady_clock::now();
  if (wall_now - image_timing_reported_ < std::chrono::seconds(10)) {
    return;
  }
  image_timing_reported_ = wall_now;
  if (const auto s = image_timing_.takeSummary()) {
    RCLCPP_INFO(
      get_logger(), "image processing: %zu frames, mean %.1f ms, p99 %.1f ms, max %.1f ms",
      s->count, s->mean, s->p99, s->max);
  }
}

std::optional<std::vector<double>> IbvsStateMachine::currentJointPositions() const
{
  if (!joint_state_ || joint_state_->name.size() != joint_state_->position.size()) {
    return std::nullopt;
  }
  std::vector<double> positions;
  for (const auto & joint : params_.joint_names) {
    const auto it = std::find(joint_state_->name.begin(), joint_state_->name.end(), joint);
    if (it == joint_state_->name.end()) {
      return std::nullopt;
    }
    positions.push_back(joint_state_->position[std::distance(joint_state_->name.begin(), it)]);
  }
  return positions;
}

bool IbvsStateMachine::robotProgramRunning() const
{
  return params_.robot_program_topic.empty() || program_running_.value_or(false);
}

std::optional<std::string> IbvsStateMachine::startRefusal() const
{
  if (!params_.site_configured) {
    return "site_configured is false: measure the marked values in the parameter file first";
  }
  if (!robotProgramRunning()) {
    return "the External Control program is not running on the robot";
  }
  return std::nullopt;
}

void IbvsStateMachine::onTimer()
{
  // With the program stopped the robot ignores commands, so the state machine must not carry
  // on as if it were following them. Only while it is responsible for motion.
  const bool in_motion_state = state_ != State::WAIT_READY && state_ != State::IDLE &&
    state_ != State::DONE && state_ != State::FAILED;
  if (in_motion_state && !robotProgramRunning()) {
    fail("the External Control program stopped running on the robot");
  }

  switch (state_) {
    case State::WAIT_READY:
      tickWaitReady();
      break;
    case State::SEARCH:
      if ((now() - search_started_).seconds() > params_.search_timeout_sec) {
        fail("the panel was not found within the search timeout");
      }
      break;
    case State::APPROACH:
      tickApproach();
      break;
    case State::SERVO:
    case State::DISPENSE: {
        const double t = now().seconds();
        switch (supervisor_.check(t)) {
          case SupervisorVerdict::CAMERA_LOST:
            fail("the camera feed stopped: no image for " + seconds(supervisor_.secondsSinceImage(t)));
            return;
          case SupervisorVerdict::EDGE_LOST:
            fail("the edge was not found for " + seconds(supervisor_.secondsEdgeMissing(t)));
            return;
          case SupervisorVerdict::OK:
            break;
        }
        const bool fresh =
          (now() - servo_command_stamp_).seconds() < params_.stale_command_sec;
        publishTwist(tracker_active_ && fresh ? servo_command_ : std::array<double, 6>{});
        break;
      }
    case State::DONE:
    case State::FAILED:
      if (velocity_active_) {
        publishTwist({});
      }
      break;
    default:
      break;
  }
}

void IbvsStateMachine::tickWaitReady()
{
  std::string missing;
  const auto need = [&missing](bool ok, const char * what) {
      if (!ok) {
        missing += std::string(missing.empty() ? "" : ", ") + what;
      }
    };
  need(K_.has_value(), "camera_info");
  need(lookup(params_.world_frame, params_.camera_frame).has_value(), "TF world->camera");
  if (!tool_T_cam_) {
    tool_T_cam_ = lookup(params_.command_frame, params_.camera_frame);
  }
  need(tool_T_cam_.has_value(), "TF command frame->camera");
  need(currentJointPositions().has_value(), "joint states");
  need(jtc_client_->action_server_is_ready(), "trajectory action");
  need(switch_client_->service_is_ready(), "switch_controller service");
  need(servo_type_client_->service_is_ready(), "servo switch_command_type service");
  if (!missing.empty()) {
    ready_since_.reset();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for: %s", missing.c_str());
    return;
  }
  if (!ready_since_) {
    ready_since_ = now();
    RCLCPP_INFO(
      get_logger(), "everything is up; the robot starts moving in %.1f s", params_.start_delay_sec);
  }
  if ((now() - *ready_since_).seconds() < params_.start_delay_sec) {
    return;
  }
  // A refused automatic start also ends in IDLE: nothing moves without a further request.
  const auto refusal = startRefusal();
  if (!params_.auto_start || refusal) {
    if (refusal) {
      RCLCPP_WARN(get_logger(), "not starting: %s", refusal->c_str());
    }
    RCLCPP_INFO(get_logger(), "ready; waiting for a call to %s", start_srv_->get_service_name());
    transitionTo(State::IDLE);
    return;
  }
  sendSurveyGoal();
}

void IbvsStateMachine::onStart(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (state_ != State::IDLE && state_ != State::SERVO && state_ != State::DISPENSE &&
    state_ != State::DONE && state_ != State::FAILED)
  {
    response->success = false;
    response->message = std::string("not accepted in state ") + toString(state_);
    return;
  }
  if (const auto refusal = startRefusal()) {
    RCLCPP_WARN(get_logger(), "start refused: %s", refusal->c_str());
    response->success = false;
    response->message = *refusal;
    return;
  }
  RCLCPP_INFO(get_logger(), "start requested in state %s", toString(state_));
  response->success = true;
  response->message = "starting";
  publishTwist({});
  tracker_active_ = false;
  converged_reported_ = false;
  servo_command_ = {};
  if (velocity_active_) {
    beginRestoreControl();
  } else {
    sendSurveyGoal();
  }
}

void IbvsStateMachine::beginRestoreControl()
{
  transitionTo(State::RESETTING);
  auto request = std::make_shared<SwitchController::Request>();
  request->activate_controllers = {params_.position_controller};
  request->deactivate_controllers = {params_.velocity_controller};
  request->strictness = SwitchController::Request::STRICT;
  request->activate_asap = true;
  request->timeout.sec = 5;

  switch_client_->async_send_request(
    request, [this](rclcpp::Client<SwitchController>::SharedFuture future) {
      if (!future.get()->ok) {
        fail("the controller manager rejected the switch back to the trajectory controller");
        return;
      }
      velocity_active_ = false;
      sendSurveyGoal();
    });
}

void IbvsStateMachine::sendSurveyGoal()
{
  // There is no planning or collision check on this move, so it must not be a fast sweep
  // from wherever the arm happens to be.
  const auto current = currentJointPositions();
  const auto duration = current ?
    surveyDuration(*current, params_.survey_joint_positions, params_.survey_limits) :
    std::nullopt;
  if (!duration) {
    fail(
      format(
        "refusing the survey move: the arm is more than %.2f rad from the survey pose, or its "
        "joint positions are unknown. Move it closer with the pendant",
        params_.survey_limits.max_joint_distance));
    return;
  }
  RCLCPP_INFO(get_logger(), "moving to the survey pose in %.1f s", *duration);
  transitionTo(State::GO_TO_SURVEY);
  FollowJointTrajectory::Goal goal;
  goal.trajectory.joint_names = params_.joint_names;
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = params_.survey_joint_positions;
  point.time_from_start = rclcpp::Duration::from_seconds(*duration);
  goal.trajectory.points.push_back(point);

  rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions options;
  options.goal_response_callback = [this](const GoalHandle::SharedPtr & handle) {
      if (!handle) {
        fail("the survey trajectory goal was rejected");
      }
    };
  options.result_callback = [this](const GoalHandle::WrappedResult & result) {
      if (state_ != State::GO_TO_SURVEY) {
        return;
      }
      if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
        fail("the survey trajectory did not succeed");
        return;
      }
      good_detections_ = 0;
      search_started_ = now();
      transitionTo(State::SEARCH);
    };
  jtc_client_->async_send_goal(goal, options);
}

void IbvsStateMachine::handleSearch(const cv::Mat & bgr)
{
  const auto world_T_cam = lookup(params_.world_frame, params_.camera_frame);
  if (!world_T_cam) {
    return;
  }
  const auto detection = detector_->detect(bgr, *K_);
  publishSearchDebug(bgr, detection ? &*detection : nullptr);
  if (!detection) {
    good_detections_ = 0;
    return;
  }

  // Locate the panel on the known table plane rather than trusting the PnP tilt,
  // then check it against what we know about the panel and the camera height.
  const auto panel = panelPoseFromCorners(
    *K_, *world_T_cam, detection->corners_px, params_.panel_top_height);
  const auto distance = distanceToPanelPlane(*world_T_cam);
  if (!panel || !distance) {
    good_detections_ = 0;
    return;
  }
  const bool size_ok = std::abs(panel->length - params_.panel_length) < params_.size_tolerance_m &&
    std::abs(panel->width - params_.panel_width) < params_.size_tolerance_m;
  const bool depth_ok = std::abs(detection->tvec[2] - *distance) < params_.depth_consistency_m;
  if (!size_ok || !depth_ok) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "rejecting detection: size %.3f x %.3f m (expected %.3f x %.3f), PnP depth %.3f m vs "
      "TF %.3f m",
      panel->length, panel->width, params_.panel_length, params_.panel_width,
      detection->tvec[2], *distance);
    good_detections_ = 0;
    return;
  }

  if (++good_detections_ < params_.consecutive_detections) {
    return;
  }
  edge_ = longEdge(*panel, params_.panel_width, params_.follow_edge_sign);
  approach_target_ = approachTarget(edge_, params_.servo_standoff, *world_T_cam);
  RCLCPP_INFO(
    get_logger(),
    "panel found: centre (%.3f, %.3f, %.3f), yaw %.1f deg; following the edge at (%.3f, %.3f)",
    panel->center[0], panel->center[1], panel->center[2], panel->yaw * 180.0 / M_PI,
    edge_.midpoint[0], edge_.midpoint[1]);
  beginSwitchControl();
}

void IbvsStateMachine::beginSwitchControl()
{
  transitionTo(State::SWITCH_CONTROL);
  auto request = std::make_shared<SwitchController::Request>();
  request->activate_controllers = {params_.velocity_controller};
  request->deactivate_controllers = {params_.position_controller};
  request->strictness = SwitchController::Request::STRICT;
  request->activate_asap = true;
  request->timeout.sec = 5;

  switch_client_->async_send_request(
    request, [this](rclcpp::Client<SwitchController>::SharedFuture future) {
      if (!future.get()->ok) {
        fail("the controller manager rejected the switch to the velocity controller");
        return;
      }
      velocity_active_ = true;
      auto type = std::make_shared<ServoCommandType::Request>();
      type->command_type = ServoCommandType::Request::TWIST;
      servo_type_client_->async_send_request(
        type, [this](rclcpp::Client<ServoCommandType>::SharedFuture f) {
          if (!f.get()->success) {
            fail("Servo refused the TWIST command type");
            return;
          }
          approach_started_ = now();
          transitionTo(State::APPROACH);
        });
    });
}

void IbvsStateMachine::tickApproach()
{
  const auto world_T_cam = lookup(params_.world_frame, params_.camera_frame);
  if (!world_T_cam) {
    publishTwist({});
    return;
  }
  if ((now() - approach_started_).seconds() > params_.approach_timeout_sec) {
    fail("the approach did not reach the target within its timeout");
    return;
  }
  const auto command = approachTwist(
    *world_T_cam, approach_target_, params_.approach_kp, params_.approach_kp,
    params_.approach_max_speed, params_.approach_max_rot_speed);
  if (command.position_error < params_.approach_tolerance &&
    command.rotation_error < params_.approach_rot_tolerance)
  {
    publishTwist({});
    tracker_active_ = false;
    converged_reported_ = false;
    supervisor_.start(now().seconds());
    if (params_.dispense_enabled) {
      beginDispense(*world_T_cam);
      transitionTo(State::DISPENSE);
    } else {
      transitionTo(State::SERVO);
    }
    return;
  }
  publishTwist(command.twist);
}

bool IbvsStateMachine::seedEdgeTracker(const cv::Mat & bgr, const cv::Matx44d & world_T_cam)
{
  const auto distance = distanceToPanelPlane(world_T_cam);
  if (!distance) {
    return false;
  }
  // Seeds well inside the visible part of the edge, projected from the panel pose.
  // They are only approximate: init() snaps them onto the real edge.
  const double half_span = 0.6 * *distance * (*K_)(0, 2) / (*K_)(0, 0);
  const auto a = projectToPixel(*K_, world_T_cam, edge_.midpoint - edge_.direction * half_span);
  const auto b = projectToPixel(*K_, world_T_cam, edge_.midpoint + edge_.direction * half_span);
  if (!a || !b || !tracker_->init(bgr, *a, *b)) {
    return false;
  }
  const vpCameraParameters cam((*K_)(0, 0), (*K_)(1, 1), (*K_)(0, 2), (*K_)(1, 2));
  vpFeatureLine s;
  tracker_->feature(cam, s);
  controller_->matchPolarity(s.getTheta());
  return true;
}

void IbvsStateMachine::handleServo(const cv::Mat & bgr)
{
  const auto world_T_cam = lookup(params_.world_frame, params_.camera_frame);
  if (!world_T_cam) {
    return;
  }
  const auto distance = distanceToPanelPlane(*world_T_cam);
  if (!distance) {
    return;
  }

  const double t = now().seconds();
  if (!tracker_active_) {
    servo_command_ = {};
    if (seedEdgeTracker(bgr, *world_T_cam)) {
      tracker_active_ = true;
      supervisor_.onEdgeLocked();
      RCLCPP_INFO(get_logger(), "edge locked (%d tracked points)", tracker_->trackedPoints());
    } else {
      // Retry on every frame; the supervisor gives up once this has lasted too long.
      supervisor_.onEdgeMissing(t);
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "could not find the edge (missing for %.1f s, giving up after %.1f s)",
        supervisor_.secondsEdgeMissing(t), params_.edge_lost_timeout_sec);
    }
    publishServoDebug(bgr, *K_, *distance, nullptr);
    return;
  }

  if (!tracker_->track(bgr)) {
    tracker_active_ = false;
    servo_command_ = {};
    converged_reported_ = false;
    supervisor_.onEdgeMissing(t);
    RCLCPP_WARN(get_logger(), "lost the edge; re-seeding from the panel pose");
    publishServoDebug(bgr, *K_, *distance, nullptr);
    return;
  }
  supervisor_.onEdgeLocked();

  const vpCameraParameters cam((*K_)(0, 0), (*K_)(1, 1), (*K_)(0, 2), (*K_)(1, 2));
  vpFeatureLine s;
  tracker_->feature(cam, s);
  auto command = controller_->computeTwist(s.getRho(), s.getTheta(), *distance);
  // One line cannot see the standoff or the position along the edge, so those come
  // from the TF distance and the configured slide speed.
  command[0] = params_.slide_speed;
  const double standoff_error = *distance - params_.servo_standoff;
  command[2] = std::clamp(
    params_.standoff_kp * standoff_error, -params_.standoff_max_speed, params_.standoff_max_speed);
  servo_command_ = command;
  servo_command_stamp_ = now();
  publishServoDebug(bgr, *K_, *distance, &command);

  const bool converged = controller_->errorNorm() < params_.converged_threshold &&
    std::abs(standoff_error) < 0.005;
  if (converged && !converged_reported_) {
    RCLCPP_INFO(
      get_logger(), "converged: feature error %.4f, standoff %.3f m", controller_->errorNorm(),
      *distance);
  }
  converged_reported_ = converged;
}

void IbvsStateMachine::beginDispense(const cv::Matx44d & world_T_cam)
{
  // Counter-clockwise seen from above, starting on the followed edge: on the +y edge the
  // travel is along -x of the panel, on the -y edge along +x.
  const cv::Vec3d travel = (-params_.follow_edge_sign) * edge_.direction;
  const cv::Vec3d in_camera = rotationOf(world_T_cam).t() * travel;
  quarter_turns_ = quarterTurnsForDirection(in_camera[0], in_camera[1]);
  leg_ = 0;
  corner_frames_ = 0;
  leg_origin_ = translationOf(world_T_cam);
  pause_until_ = now();
  servo_command_ = {};
  last_line_.reset();
  tracker_->setMinTrackedFraction(params_.dispense_min_tracked_fraction);
  controller_->setLambda(params_.dispense_lambda);
  RCLCPP_INFO(
    get_logger(), "dispense lap: starting at %.0f deg of virtual camera rotation",
    quarter_turns_ * 90.0);
}

bool IbvsStateMachine::seedVirtualEdge(
  const cv::Mat & virtual_bgr, const cv::Matx33d & K, bool ahead, bool use_last_line)
{
  // The edge is held near the image centre row by the servo, so seeds on that row are
  // enough in general; init() snaps them onto the real edge. After a loss the edge may be
  // well away from that row (the part moved faster than the arm followed), and the last
  // tracked line is the better guess.
  const double w = virtual_bgr.cols;
  const double near = 0.05 * w;
  const double far = 0.40 * w;
  const double col_a = ahead ? K(0, 2) + near : K(0, 2) - far;
  const double col_b = ahead ? K(0, 2) + far : K(0, 2) - near;
  const auto row_at = [&](double col) {
      if (use_last_line && last_line_) {
        // ViSP pixel convention: i cos(theta) + j sin(theta) = rho, i = row, j = column.
        const double c = std::cos((*last_line_)[1]);
        if (std::abs(c) > 0.5) {
          return ((*last_line_)[0] - col * std::sin((*last_line_)[1])) / c;
        }
      }
      return K(1, 2);
    };
  const cv::Point2d a(col_a, row_at(col_a));
  const cv::Point2d b(col_b, row_at(col_b));
  if (!tracker_->init(virtual_bgr, a, b)) {
    return false;
  }
  const vpCameraParameters cam(K(0, 0), K(1, 1), K(0, 2), K(1, 2));
  vpFeatureLine s;
  tracker_->feature(cam, s);
  controller_->matchPolarity(s.getTheta());
  return true;
}

void IbvsStateMachine::handleDispense(const cv::Mat & bgr)
{
  const auto world_T_cam = lookup(params_.world_frame, params_.camera_frame);
  if (!world_T_cam) {
    return;
  }
  const auto distance = distanceToPanelPlane(*world_T_cam);
  if (!distance) {
    return;
  }

  // Everything below happens in the virtual camera of this leg, in which the edge is
  // horizontal and the travel is towards +x.
  const cv::Mat view = rotateImage(bgr, quarter_turns_);
  const cv::Matx33d Kv = rotateIntrinsics(*K_, bgr.size(), quarter_turns_);
  const vpCameraParameters cam(Kv(0, 0), Kv(1, 1), Kv(0, 2), Kv(1, 2));
  const cv::Vec3d position = translationOf(*world_T_cam);
  const double along = std::hypot(position[0] - leg_origin_[0], position[1] - leg_origin_[1]);
  const std::string note = format(
    "leg %d of 5, %.2f m along, virtual camera turned %d deg", leg_ + 1, along,
    quarter_turns_ * 90);

  const double t = now().seconds();
  if (!tracker_active_) {
    servo_command_ = {};
    const bool ahead = along < kAheadSeedDistance;
    if ((last_line_ && seedVirtualEdge(view, Kv, ahead, true)) ||
      seedVirtualEdge(view, Kv, ahead, false))
    {
      tracker_active_ = true;
      supervisor_.onEdgeLocked();
      RCLCPP_INFO(get_logger(), "edge locked (%d tracked points)", tracker_->trackedPoints());
    } else {
      supervisor_.onEdgeMissing(t);
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "could not find the edge (missing for %.1f s, giving up after %.1f s)",
        supervisor_.secondsEdgeMissing(t), params_.edge_lost_timeout_sec);
    }
    publishServoDebug(view, Kv, *distance, nullptr, note);
    return;
  }

  if (!tracker_->track(view)) {
    tracker_active_ = false;
    servo_command_ = {};
    supervisor_.onEdgeMissing(t);
    RCLCPP_WARN(get_logger(), "lost the edge; re-seeding");
    publishServoDebug(view, Kv, *distance, nullptr, note);
    return;
  }
  supervisor_.onEdgeLocked();
  last_line_ = tracker_->rhoTheta();

  vpFeatureLine s;
  tracker_->feature(cam, s);
  auto command = controller_->computeTwist(s.getRho(), s.getTheta(), *distance);
  // Across the edge and about the optical axis: IBVS. Along the edge: the pre-programmed
  // speed (not while a corner has just been turned). Standoff: from the TF distance.
  const bool paused = now() < pause_until_;
  command[0] = paused ? 0.0 : params_.dispense_speed;
  const double standoff_error = *distance - params_.servo_standoff;
  command[2] = std::clamp(
    params_.standoff_kp * standoff_error, -params_.standoff_max_speed, params_.standoff_max_speed);
  servo_command_ = twistFromVirtual(command, quarter_turns_);
  servo_command_stamp_ = now();
  publishServoDebug(view, Kv, *distance, &command, note);

  // End of the lap: half of the starting edge after the fourth corner.
  if (leg_ >= 4) {
    if (along >= 0.5 * params_.panel_length) {
      RCLCPP_INFO(get_logger(), "dispense lap complete");
      servo_command_ = {};
      tracker_active_ = false;
      publishTwist({});
      transitionTo(State::DONE);
    }
    return;
  }

  // Has the camera reached the corner at the end of this side?
  if (along < params_.corner_min_leg_distance) {
    return;
  }
  const cv::Vec2d rho_theta = tracker_->rhoTheta();
  const auto corner = corner_finder_->find(
    view, rho_theta[0], rho_theta[1], Kv(0, 2) - 0.25 * view.cols);
  if (corner && *corner <= Kv(0, 2) + params_.corner_tolerance_px) {
    ++corner_frames_;
  } else {
    corner_frames_ = 0;
  }
  if (corner_frames_ >= params_.corner_confirm_frames) {
    RCLCPP_INFO(
      get_logger(), "corner %d reached after %.2f m (corner at column %.0f, centre %.0f)",
      leg_ + 1, along, *corner, Kv(0, 2));
    ++leg_;
    quarter_turns_ = (quarter_turns_ + 1) % 4;  // the lap is counter-clockwise
    corner_frames_ = 0;
    last_line_.reset();
    leg_origin_ = position;
    pause_until_ = now() + rclcpp::Duration::from_seconds(params_.corner_pause_sec);
    tracker_active_ = false;
    servo_command_ = {};
    publishTwist({});
  }
}

bool IbvsStateMachine::debugWanted() const {return debug_pub_->get_subscription_count() > 0;}

void IbvsStateMachine::publishDebugImage(const cv::Mat & annotated)
{
  debug_pub_->publish(*cv_bridge::CvImage(image_header_, "bgr8", annotated).toImageMsg());
}

void IbvsStateMachine::publishSearchDebug(const cv::Mat & bgr, const PanelDetection * detection)
{
  if (!debugWanted()) {
    return;
  }
  cv::Mat image = bgr.clone();
  if (detection) {
    std::vector<cv::Point> outline;
    for (const auto & c : detection->corners_px) {
      outline.emplace_back(cvRound(c.x), cvRound(c.y));
    }
    cv::polylines(image, outline, true, kGreen, 3, cv::LINE_AA);
    for (size_t i = 0; i < outline.size(); ++i) {
      cv::circle(image, outline[i], 9, kYellow, -1, cv::LINE_AA);
      cv::putText(
        image, std::to_string(i), outline[i] + cv::Point(12, -12), cv::FONT_HERSHEY_SIMPLEX, 0.9,
        kYellow, 2, cv::LINE_AA);
    }
    label(image, format("SEARCH: panel found (%d of %d frames)", good_detections_,
      params_.consecutive_detections), 0);
  } else {
    label(image, "SEARCH: panel not found", 0);
  }
  label(image, "green: detected panel outline, corners 0-3", 1);
  publishDebugImage(image);
}

void IbvsStateMachine::publishServoDebug(
  const cv::Mat & bgr, const cv::Matx33d & K, double distance,
  const std::array<double, 6> * command, const std::string & note)
{
  if (!debugWanted()) {
    return;
  }
  cv::Mat image = bgr.clone();
  const double t = now().seconds();
  if (tracker_active_) {
    // The desired line is horizontal at normalised y = desired_rho / sin(theta*), and
    // sin(theta*) is the polarity sign (+1 dark below the edge, -1 above). It is drawn
    // thick and underneath, and the tracked line thin on top, so both stay visible when
    // they coincide at convergence.
    const vpCameraParameters cam(K(0, 0), K(1, 1), K(0, 2), K(1, 2));
    vpFeatureLine s;
    tracker_->feature(cam, s);
    const double polarity = s.getTheta() >= 0.0 ? 1.0 : -1.0;
    const double row = K(1, 2) + K(1, 1) * params_.desired_rho / polarity;
    cv::line(
      image, cv::Point(0, cvRound(row)), cv::Point(image.cols, cvRound(row)), kCyan, 7, cv::LINE_AA);
    for (const auto & p : tracker_->sitePixels()) {
      cv::circle(image, cv::Point(cvRound(p.x), cvRound(p.y)), 3, kGreen, -1, cv::LINE_AA);
    }
    const cv::Vec2d rho_theta = tracker_->rhoTheta();
    drawPixelLine(image, rho_theta[0], rho_theta[1], kRed);
    label(image, format("SERVO: edge locked, %d points", tracker_->trackedPoints()), 0);
  } else {
    label(image, format("SERVO: edge missing for %.1f s", supervisor_.secondsEdgeMissing(t)), 0);
  }
  label(image, format("standoff %.3f m (target %.3f m)", distance, params_.servo_standoff), 1);
  if (command) {
    label(image, format("vy %+.4f m/s  wz %+.4f rad/s  error %.4f", (*command)[1], (*command)[5],
      controller_->errorNorm()), 2);
  }
  label(image, "red: tracked edge   cyan: desired edge   green: moving-edge points", 3);
  if (!note.empty()) {
    label(image, note, 4);
  }
  publishDebugImage(image);
}

void IbvsStateMachine::transitionTo(State next)
{
  state_ = next;
  RCLCPP_INFO(get_logger(), "state -> %s", toString(next));
  std_msgs::msg::String msg;
  msg.data = toString(next);
  state_pub_->publish(msg);
}

void IbvsStateMachine::fail(const std::string & reason)
{
  RCLCPP_ERROR(get_logger(), "FAILED: %s", reason.c_str());
  servo_command_ = {};
  transitionTo(State::FAILED);
}

void IbvsStateMachine::publishTwist(const std::array<double, 6> & twist_camera_frame)
{
  if (!tool_T_cam_) {
    return;
  }
  const auto t = twistInParent(*tool_T_cam_, twist_camera_frame);
  geometry_msgs::msg::TwistStamped msg;
  msg.header.stamp = now();
  msg.header.frame_id = params_.command_frame;
  msg.twist.linear.x = t[0];
  msg.twist.linear.y = t[1];
  msg.twist.linear.z = t[2];
  msg.twist.angular.x = t[3];
  msg.twist.angular.y = t[4];
  msg.twist.angular.z = t[5];
  twist_pub_->publish(msg);
}

std::optional<cv::Matx44d> IbvsStateMachine::lookup(
  const std::string & target, const std::string & source)
{
  try {
    const auto tf = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero).transform;
    const double n = std::sqrt(
      tf.rotation.x * tf.rotation.x + tf.rotation.y * tf.rotation.y +
      tf.rotation.z * tf.rotation.z + tf.rotation.w * tf.rotation.w);
    const double x = tf.rotation.x / n, y = tf.rotation.y / n, z = tf.rotation.z / n,
      w = tf.rotation.w / n;
    return cv::Matx44d(
      1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), tf.translation.x,
      2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), tf.translation.y,
      2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), tf.translation.z,
      0, 0, 0, 1);
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

std::optional<double> IbvsStateMachine::distanceToPanelPlane(const cv::Matx44d & world_T_cam) const
{
  // z component of the optical axis in the world; about -1 when looking straight down.
  const double axis_z = rotationOf(world_T_cam)(2, 2);
  if (axis_z > -0.5) {
    return std::nullopt;
  }
  return (translationOf(world_T_cam)[2] - params_.panel_top_height) / -axis_z;
}

}  // namespace ur30_ibvs
