// Copyright 2023 Universidad Politécnica de Madrid
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Universidad Politécnica de Madrid nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

/**
 * @file pixhawk_platform.cpp
 *
 * PixhawkPlatform class implementation
 *
 * @author Miguel Fernández Cortizas
 *         Rafael Pérez Seguí
 *         Pedro Arias Pérez
 *         Javier Melero Deza
 */

#include <cstdio>

#include "pixhawk_platform.hpp"

namespace as2_platform_pixhawk
{

PixhawkPlatform::PixhawkPlatform(const rclcpp::NodeOptions & options)
: as2::AerialPlatform(options)
{
  platform_info_msg_.connected = false;
  configureSensors();

  base_link_frame_id_ = this->getBaseFrameId();
  odom_frame_id_ = this->getOdomFrameId();
  max_thrust_ = this->getParameter<double>("max_thrust");
  min_thrust_ = this->getParameter<double>("min_thrust");
  external_odom_ = this->getParameter<bool>("external_odom");

  std::string fmu_prefix = "";
  fmu_prefix = this->getParameter<std::string>("fmu_prefix");

  target_system_id_ = 1;
  target_system_id_ = this->getParameter<int>("target_system_id");
  if (!this->has_parameter("odom_rate_hz")) {
    this->declare_parameter<double>("odom_rate_hz", 50.0);
  }
  const double odom_rate_hz = this->get_parameter("odom_rate_hz").as_double();
  odom_period_s_ = odom_rate_hz > 0.0 ? 1.0 / odom_rate_hz : 0.0;
  RCLCPP_INFO(this->get_logger(), "Odometry to AS2: %s", odom_rate_hz > 0.0 ?
    (std::to_string(static_cast<int>(odom_rate_hz)) + " Hz").c_str() : "every PX4 message");

  RCLCPP_INFO(this->get_logger(), "Max thrust: %f", max_thrust_);
  RCLCPP_INFO(this->get_logger(), "Min thrust: %f", min_thrust_);
  RCLCPP_INFO(
    this->get_logger(), "Simulation mode: %s",
    this->getParameter<bool>("use_sim_time") ? "true" : "false");
  RCLCPP_INFO(this->get_logger(), "External odometry mode: %s", external_odom_ ? "true" : "false");
  RCLCPP_INFO(this->get_logger(), "FMU prefix: %s", fmu_prefix.c_str());

  as2::frame::eulerToQuaternion(M_PI, 0.0, M_PI_2, q_ned_to_enu_);
  q_enu_to_ned_ = q_ned_to_enu_;
  as2::frame::eulerToQuaternion(M_PI, 0.0, 0.0, q_aircraft_to_baselink_);
  q_baselink_to_aircraft_ = q_aircraft_to_baselink_;

  // declare PX4 subscribers
  px4_imu_sub_ = this->create_subscription<px4_msgs::msg::SensorCombined>(
    fmu_prefix + "/fmu/out/sensor_combined", rclcpp::SensorDataQoS(),
    std::bind(&PixhawkPlatform::px4imuCallback, this, std::placeholders::_1));

  // px4_timesync_sub_ = this->create_subscription<px4_msgs::msg::TimesyncStatus>(
  //     fmu_prefix + "/fmu/out/timesync_status", rclcpp::SensorDataQoS(),
  //     [this](const px4_msgs::msg::TimesyncStatus::UniquePtr msg) {
  //       timestamp_.store(msg->timestamp);
  //     });

  px4_vehicle_control_mode_sub_ = this->create_subscription<px4_msgs::msg::VehicleControlMode>(
    fmu_prefix + "/fmu/out/vehicle_control_mode", rclcpp::SensorDataQoS(),
    std::bind(&PixhawkPlatform::px4VehicleControlModeCallback, this, std::placeholders::_1));

  fmu_prefix_ = fmu_prefix;
  startGpsFormatCheck();

  // Versioned PX4 message: battery_status_v1 with PX4 main; translation_node adapts older firmware.
  px4_battery_sub_ = this->create_subscription<px4_msgs::msg::BatteryStatus>(
    px4_compat::topicName<px4_msgs::msg::BatteryStatus>(fmu_prefix + "/fmu/out/battery_status"),
    rclcpp::SensorDataQoS(),
    std::bind(&PixhawkPlatform::px4BatteryCallback, this, std::placeholders::_1));

  px4_odometry_sub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
    fmu_prefix + "/fmu/out/vehicle_odometry", rclcpp::SensorDataQoS(),
    std::bind(&PixhawkPlatform::px4odometryCallback, this, std::placeholders::_1));

  if (external_odom_) {
    // In real flights, the odometry is published by the onboard computer.
    external_odometry_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      this->generate_global_name(as2_names::topics::self_localization::twist),
      as2_names::topics::self_localization::qos,
      std::bind(&PixhawkPlatform::externalOdomCb, this, std::placeholders::_1));

    static auto px4_publish_vo_timer = this->create_wall_timer(
      std::chrono::milliseconds(10), [this]() {this->PX4publishVisualOdometry();});
  }

  // declare PX4 publishers
  px4_offboard_control_mode_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
    fmu_prefix + "/fmu/in/offboard_control_mode", rclcpp::SensorDataQoS());
  px4_trajectory_setpoint_pub_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
    fmu_prefix + "/fmu/in/trajectory_setpoint", rclcpp::SensorDataQoS());
  px4_vehicle_command_pub_ = this->create_publisher<px4_msgs::msg::VehicleCommand>(
    fmu_prefix + "/fmu/in/vehicle_command", rclcpp::SensorDataQoS());
  px4_visual_odometry_pub_ = this->create_publisher<px4_msgs::msg::VehicleOdometry>(
    fmu_prefix + "/fmu/in/vehicle_visual_odometry", rclcpp::SensorDataQoS());


  // Defer service replies until telemetry confirms the requested state. The
  // executor remains free to receive feedback and send the Offboard heartbeat.
  // Other AerialPlatform backends retain their original synchronous semantics.
  set_arming_state_srv_.reset();
  set_offboard_mode_srv_.reset();
  set_arming_state_srv_ = create_service<std_srvs::srv::SetBool>(
    as2_names::services::platform::set_arming_state,
    [this](std::shared_ptr<rmw_request_id_t> header,
    std::shared_ptr<std_srvs::srv::SetBool::Request> request) {
      startStateRequest(false, header, request->data);
    });
  set_offboard_mode_srv_ = create_service<std_srvs::srv::SetBool>(
    as2_names::services::platform::set_offboard_mode,
    [this](std::shared_ptr<rmw_request_id_t> header,
    std::shared_ptr<std_srvs::srv::SetBool::Request> request) {
      startStateRequest(true, header, request->data);
    });
}

void PixhawkPlatform::configureSensors()
{
  imu_sensor_ptr_ = std::make_unique<as2::sensors::Imu>("imu", this);
  battery_sensor_ptr_ = std::make_unique<as2::sensors::Battery>("battery", this);
  gps_sensor_ptr_ = std::make_unique<as2::sensors::GPS>("gps", this);

  odometry_raw_estimation_ptr_ =
    std::make_unique<as2::sensors::Sensor<nav_msgs::msg::Odometry>>("odom", this);
}

void PixhawkPlatform::replyStateRequest(
  bool offboard, const std::shared_ptr<rmw_request_id_t> & header, bool success)
{
  std_srvs::srv::SetBool::Response response;
  response.success = success;
  response.message = success ? "Confirmed by PX4" : "PX4 state not confirmed or control unavailable";
  try {
    (offboard ? set_offboard_mode_srv_ : set_arming_state_srv_)->send_response(*header, response);
  } catch (const std::exception & ex) {
    RCLCPP_WARN(get_logger(), "State service client disconnected: %s", ex.what());
  }
}

void PixhawkPlatform::startStateRequest(
  bool offboard, const std::shared_ptr<rmw_request_id_t> & header, bool desired)
{
  auto & pending = offboard ? offboard_request_ : arming_request_;
  if (pending.header && pending.desired == desired) {
    // SITL 2026-11-06: the land behaviour's disarm was still waiting for PX4 when the mission's own
    // Disarm step asked again; refusing it sent the mission into recovery (a second landing on a
    // disarmed drone). The same request now waits for the same PX4 confirmation.
    pending.joined.push_back(header);
    return;
  }
  if (pending.header || !(offboard ? ownSetOffboardControl(desired) : ownSetArmingState(desired))) {
    replyStateRequest(offboard, header, false);
    return;
  }
  pending.header = header;
  pending.desired = desired;
  pending.started = SteadyClock::now();
  completeStateRequests();
}

void PixhawkPlatform::completeStateRequests()
{
  for (const bool offboard : {false, true}) {
    auto & pending = offboard ? offboard_request_ : arming_request_;
    if (!pending.header) {continue;}
    const bool confirmed = fcStateFresh() &&
      (offboard ? fc_offboard_ : fc_armed_) == pending.desired &&
      (!offboard || !pending.desired || offboard_session_ == Session::ACTIVE);
    // A disarm after touchdown waits for PX4's land detector (sendCommand keeps it pushing down).
    const double limit_s = (!offboard && !pending.desired) ? 10.0 : 5.0;
    const bool failed = !fcStateFresh() ||
      (offboard && pending.desired && offboard_session_ == Session::IDLE) ||
      std::chrono::duration<double>(SteadyClock::now() - pending.started).count() > limit_s;
    if (!offboard && !pending.desired && !confirmed && !failed && fc_armed_ &&
      std::chrono::duration<double>(SteadyClock::now() - last_disarm_sent_).count() > 0.5)
    {
      // PX4 denies a disarm until it has detected the landing ("Disarming denied: not landed").
      PX4disarm();
      last_disarm_sent_ = SteadyClock::now();
    }
    if (confirmed || failed) {
      replyStateRequest(offboard, pending.header, confirmed);
      for (const auto & other : pending.joined) {replyStateRequest(offboard, other, confirmed);}
      pending.header.reset();
      pending.joined.clear();
    }
  }
}

bool PixhawkPlatform::ownSetArmingState(bool state)
{
  if (!fcStateFresh()) {return false;}
  if (state) {
    set_disarm_ = false;
    if (fc_armed_) {return true;}
    if (offboard_session_ == Session::PRESTREAM || offboard_session_ == Session::WAIT_CONFIRMATION) {
      // A mission may request Offboard then arm immediately. Wait for FC confirmation.
      arm_pending_ = true;
    } else {
      PX4arm();
    }
  } else {
    arm_pending_ = false;
    if (fc_armed_) {
      PX4disarm();
      last_disarm_sent_ = SteadyClock::now();
    }
  }
  return true;  // Request queued/sent; only FC feedback updates PlatformInfo.
}

bool PixhawkPlatform::ownSetOffboardControl(bool offboard)
{
  if (!offboard) {
    const bool release = mayPublishSetpoint();
    revokeControl("Offboard released");
    if (release) {
      // Explicit release requests Position mode, never changes an already manual mode.
      PX4publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 3);
    }
    return true;
  }
  if (!fcStateFresh()) {return false;}
  if (offboard_session_ != Session::IDLE) {return true;}
  if (fc_offboard_ && fc_armed_) {
    // Flying in someone else's Offboard session: never take it over.
    RCLCPP_ERROR(get_logger(), "AERIXIS has no control session: leave Offboard before requesting it again");
    return false;
  }
  if (fc_offboard_) {
    // 2026-11-12: PX4 stays in Offboard after a disarm (mission end, GCS arm test, cancel), and every
    // later mission was refused here. Disarmed, nothing flies: start a fresh session as usual.
    RCLCPP_INFO(get_logger(), "PX4 still in Offboard while disarmed: AERIXIS starts a new session");
  }
  resetActuatorCommandMsgs();
  has_mode_settled_ = false;
  platform_info_msg_.current_control_mode = as2_msgs::msg::ControlMode();
  command_epoch_ns_ = now().nanoseconds();
  offboard_session_ = Session::PRESTREAM;
  session_started_ = SteadyClock::now();
  last_heartbeat_ = session_started_;
  commands_started_ = false;
  RCLCPP_INFO(get_logger(), "AERIXIS preparing Offboard: heartbeat only until PX4 confirms");
  return true;
}

bool PixhawkPlatform::ownSetPlatformControlMode(const as2_msgs::msg::ControlMode & msg)
{
  px4_offboard_control_mode_ = px4_msgs::msg::OffboardControlMode();  // RESET CONTROL MODE

  // The PX4 setpoints are built from the local reference frame of the vehicle
  setCommandPoseFrameId(odom_frame_id_);
  setCommandTwistFrameId(odom_frame_id_);

  /* PIXHAWK CONTROL MODES:
  px4_offboard_control_mode_.position      ->  x,y,z
  px4_offboard_control_mode_.velocity      ->  vx,vy,vz
  px4_offboard_control_mode_.acceleration  ->  ax,ay,az
  px4_offboard_control_mode_.attitude      ->  q(r,p,y) + T(tx,ty,tz) in
  multicopters tz = -Collective_Thrust px4_offboard_control_mode_.body_rate ->
  p ,q ,r  + T(tx,ty,tz) in multicopters tz = -Collective_Thrust */

  switch (msg.control_mode) {
    case as2_msgs::msg::ControlMode::POSITION: {
        px4_offboard_control_mode_.position = true;
        RCLCPP_INFO(this->get_logger(), "POSITION_MODE ENABLED");
      } break;
    case as2_msgs::msg::ControlMode::SPEED: {
        px4_offboard_control_mode_.velocity = true;
        RCLCPP_INFO(this->get_logger(), "SPEED_MODE ENABLED");
      } break;
    default:
      RCLCPP_WARN(this->get_logger(), "CONTROL MODE %d NOT SUPPORTED", msg.control_mode);
      has_mode_settled_ = false;
      return false;
  }

  resetActuatorCommandMsgs();
  command_epoch_ns_ = now().nanoseconds();
  commands_started_ = false;
  if (offboard_session_ == Session::ACTIVE) {session_started_ = SteadyClock::now();}
  has_mode_settled_ = true;
  return true;
}

float yawEnuToAircraft(geometry_msgs::msg::PoseStamped command_pose_msg)
{
  tf2::Quaternion q_input(command_pose_msg.pose.orientation.x, command_pose_msg.pose.orientation.y,
    command_pose_msg.pose.orientation.z, command_pose_msg.pose.orientation.w);

  tf2::Matrix3x3 m_input(q_input);
  double roll, pitch, yaw;
  m_input.getRPY(roll, pitch, yaw);

  return -yaw + M_PI_2;
}

bool PixhawkPlatform::fcStateFresh() const
{
  return fc_seen_ && std::chrono::duration<double>(SteadyClock::now() - last_fc_state_).count() < 1.5;
}

bool PixhawkPlatform::mayPublishSetpoint() const
{
  return offboard_session_ == Session::ACTIVE && fcStateFresh() && fc_offboard_;
}

void PixhawkPlatform::revokeControl(const char * reason)
{
  if (offboard_session_ != Session::IDLE) {
    RCLCPP_WARN(get_logger(), "AERIXIS control stopped: %s", reason);
  }
  offboard_session_ = Session::IDLE;
  arm_pending_ = false;
  commands_started_ = false;
  has_mode_settled_ = false;
  platform_info_msg_.current_control_mode = as2_msgs::msg::ControlMode();
  resetActuatorCommandMsgs();
}

void PixhawkPlatform::publishHeartbeat()
{
  px4_offboard_control_mode_.timestamp = now().nanoseconds() / 1000;
  px4_offboard_control_mode_pub_->publish(px4_offboard_control_mode_);
  last_heartbeat_ = SteadyClock::now();
}

bool PixhawkPlatform::referencesFresh() const
{
  const auto fresh = [this](const builtin_interfaces::msg::Time & stamp) {
      const int64_t ns = rclcpp::Time(stamp).nanoseconds();
      const int64_t age = this->now().nanoseconds() - ns;
      return ns > command_epoch_ns_ && age >= 0 && age < 500000000;
    };
  const auto mode = platform_info_msg_.current_control_mode;
  if (!has_mode_settled_) {return false;}
  if (mode.control_mode == as2_msgs::msg::ControlMode::POSITION && !fresh(command_pose_msg_.header.stamp)) {
    return false;
  }
  if (mode.control_mode == as2_msgs::msg::ControlMode::SPEED && !fresh(command_twist_msg_.header.stamp)) {
    return false;
  }
  if (mode.yaw_mode == as2_msgs::msg::ControlMode::YAW_ANGLE) {
    return fresh(command_pose_msg_.header.stamp);
  }
  return fresh(command_twist_msg_.header.stamp);
}

void PixhawkPlatform::sendCommand()
{
  const auto tick = SteadyClock::now();
  completeStateRequests();
  platform_info_msg_.connected = fcStateFresh();
  if (!fcStateFresh()) {
    revokeControl("FC mode feedback timed out");
    return;
  }
  if (offboard_session_ == Session::IDLE) {return;}
  if (offboard_session_ == Session::PRESTREAM || offboard_session_ == Session::WAIT_CONFIRMATION) {
    // ROS 2 proof-of-life is separate from the flight setpoint. Never write a
    // setpoint into PX4's shared uORB controller topics while another mode flies.
    if (std::chrono::duration<double>(tick - last_heartbeat_).count() > 0.3) {
      revokeControl("Offboard preparation interrupted");
      return;
    }
    px4_offboard_control_mode_ = px4_msgs::msg::OffboardControlMode();
    px4_offboard_control_mode_.velocity = true;
    publishHeartbeat();
    const double elapsed = std::chrono::duration<double>(tick - session_started_).count();
    if (offboard_session_ == Session::PRESTREAM && elapsed >= 1.2) {
      PX4publishOffboardControlMode();
      offboard_session_ = Session::WAIT_CONFIRMATION;
      session_started_ = tick;
    } else if (offboard_session_ == Session::WAIT_CONFIRMATION && elapsed > 3.0) {
      revokeControl("PX4 did not confirm Offboard");
    }
    return;
  }
  if (!mayPublishSetpoint()) {return;}
  if (platform_info_msg_.status.state == as2_msgs::msg::PlatformStatus::EMERGENCY) {
    ownStopPlatform();
    return;
  }
  if (arm_pending_) {
    arm_pending_ = false;
    if (!fc_armed_) {PX4arm();}
  }
  if (fc_armed_ && arming_request_.header && !arming_request_.desired &&
    platform_info_msg_.status.state == as2_msgs::msg::PlatformStatus::LANDED)
  {
    // Disarm requested after AS2 landed: keep commanding a descent (PX4's land speed) so PX4's
    // land detector sees ground contact and accepts the disarm. A hover hold here kept hover
    // thrust and PX4 never detected the landing (SITL 2026-11-06: "Disarming denied: not landed").
    resetTrajectorySetpoint();
    px4_trajectory_setpoint_.velocity = {0.0f, 0.0f, 0.7f};   // NED: down
    px4_trajectory_setpoint_.yawspeed = 0.0f;
    px4_offboard_control_mode_ = px4_msgs::msg::OffboardControlMode();
    px4_offboard_control_mode_.velocity = true;
    PX4publishTrajectorySetpoint();
    return;
  }
  if (fc_armed_ && referencesFresh()) {
    // Use the AS2 frame conversion; the old override silently skipped this.
    if (as2::control_mode::convertCommandsToFrame(
        *tf_handler_, getCommandPoseFrameId(), getCommandTwistFrameId(),
        platform_info_msg_.current_control_mode,
        command_pose_msg_, command_twist_msg_, command_trajectory_msg_) && ownSendCommand())
    {
      commands_started_ = true;
      last_command_ = tick;
      return;
    }
    revokeControl("Invalid command or unavailable command frame");
    return;
  }
  // AERIXIS (2026-11-06, SITL): the mission pauses its references for up to ~2 s in normal use
  // (control-mode switches between operations; the motion controller then waits for the next
  // reference). Revoking at the first 0.5 s gap dropped Offboard in the middle of a person approach.
  // A pause is now a bounded STOP: zero velocity (never the old target) for kCommandGapHoldS, then
  // the session is revoked, so a dead controller still cannot keep the aircraft under Pi control.
  constexpr double kEntryHoldS = 5.0;
  constexpr double kCommandGapHoldS = 3.0;
  const double waited = std::chrono::duration<double>(
    tick - (commands_started_ ? last_command_ : session_started_)).count();
  if (waited > (commands_started_ ? kCommandGapHoldS : kEntryHoldS)) {
    // Do not keep a dead controller alive with an independent heartbeat.
    revokeControl("No fresh controller command");
    return;
  }
  // Bounded hold (entry, or a pause between commands): zero velocity, no stale motion.
  // PX4, not the Pi, computes the thrust needed to hold zero velocity.
  resetTrajectorySetpoint();
  px4_trajectory_setpoint_.velocity = {0.0f, 0.0f, 0.0f};
  px4_trajectory_setpoint_.yawspeed = 0.0f;
  px4_offboard_control_mode_ = px4_msgs::msg::OffboardControlMode();
  px4_offboard_control_mode_.velocity = true;
  PX4publishTrajectorySetpoint();
}

bool PixhawkPlatform::ownSendCommand()
{
  if (!mayPublishSetpoint() || !referencesFresh()) {return false;}
  as2_msgs::msg::ControlMode platform_control_mode = this->getControlMode();

  // Switch case to set setpoint
  switch (platform_control_mode.control_mode) {
    case as2_msgs::msg::ControlMode::POSITION: {
        px4_offboard_control_mode_ = px4_msgs::msg::OffboardControlMode();
        px4_offboard_control_mode_.position = true;
        this->resetTrajectorySetpoint();
        if (platform_control_mode.yaw_mode == as2_msgs::msg::ControlMode::YAW_ANGLE) {
          px4_trajectory_setpoint_.yaw = yawEnuToAircraft(this->command_pose_msg_);
        } else {
          // ENU --> NED
          px4_trajectory_setpoint_.yawspeed = -command_twist_msg_.twist.angular.z;
        }

        Eigen::Vector3d position_enu;
        position_enu.x() = this->command_pose_msg_.pose.position.x;
        position_enu.y() = this->command_pose_msg_.pose.position.y;
        position_enu.z() = this->command_pose_msg_.pose.position.z;

        // TODO(miferco97): px4_ros_com done
        const Eigen::PermutationMatrix<3> ned_enu_reflection_xy(Eigen::Vector3i(1, 0, 2));
        const Eigen::DiagonalMatrix<double, 3> ned_enu_reflection_z(1, 1, -1);
        Eigen::Vector3d position_ned = ned_enu_reflection_xy *
          (ned_enu_reflection_z * position_enu);
        // Eigen::Vector3d position_ned = px4_ros_com::frame_transforms::transform_static_frame(
        //     position_enu, px4_ros_com::frame_transforms::StaticTF::ENU_TO_NED);

        px4_trajectory_setpoint_.position[0] = position_ned.x();
        px4_trajectory_setpoint_.position[1] = position_ned.y();
        px4_trajectory_setpoint_.position[2] = position_ned.z();
      } break;
    case as2_msgs::msg::ControlMode::SPEED: {
        px4_offboard_control_mode_ = px4_msgs::msg::OffboardControlMode();
        px4_offboard_control_mode_.velocity = true;
        this->resetTrajectorySetpoint();
        if (platform_control_mode.yaw_mode == as2_msgs::msg::ControlMode::YAW_ANGLE) {
          px4_trajectory_setpoint_.yaw = yawEnuToAircraft(this->command_pose_msg_);
        } else {
          // ENU --> NED
          px4_trajectory_setpoint_.yawspeed = -command_twist_msg_.twist.angular.z;
        }

        Eigen::Vector3d speed_enu;
        speed_enu.x() = this->command_twist_msg_.twist.linear.x;
        speed_enu.y() = this->command_twist_msg_.twist.linear.y;
        speed_enu.z() = this->command_twist_msg_.twist.linear.z;

        // TODO(miferco97): px4_ros_com done
        const Eigen::PermutationMatrix<3> ned_enu_reflection_xy(Eigen::Vector3i(1, 0, 2));
        const Eigen::DiagonalMatrix<double, 3> ned_enu_reflection_z(1, 1, -1);
        Eigen::Vector3d speed_ned = ned_enu_reflection_xy * (ned_enu_reflection_z * speed_enu);
        // Eigen::Vector3d speed_ned = px4_ros_com::frame_transforms::transform_static_frame(
        //     speed_enu, px4_ros_com::frame_transforms::StaticTF::ENU_TO_NED);

        px4_trajectory_setpoint_.velocity[0] = speed_ned.x();
        px4_trajectory_setpoint_.velocity[1] = speed_ned.y();
        px4_trajectory_setpoint_.velocity[2] = speed_ned.z();
      } break;
    default:
      return false;
  }

  // Reject nonfinite translation/yaw before reaching PX4.
  const auto & v = px4_offboard_control_mode_.position ?
    px4_trajectory_setpoint_.position : px4_trajectory_setpoint_.velocity;
  for (const float component : v) {if (!std::isfinite(component)) {return false;}}
  const float yaw = platform_control_mode.yaw_mode == as2_msgs::msg::ControlMode::YAW_ANGLE ?
    px4_trajectory_setpoint_.yaw : px4_trajectory_setpoint_.yawspeed;
  if (!std::isfinite(yaw)) {return false;}
  PX4publishTrajectorySetpoint();
  return true;
}

void PixhawkPlatform::ownKillSwitch()
{
  RCLCPP_ERROR(this->get_logger(), "KILL SWITCH TRIGGERED");
  // Forced disarm (MAV_CMD_COMPONENT_ARM_DISARM, param2 21196): motors stop at once, also in the
  // air. The old /fmu/in/manual_control_switches publication never reached PX4: no PX4 version
  // bridges that topic over uXRCE-DDS (found 2026-11-16).
  PX4publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f, 21196.0f);
}

void PixhawkPlatform::ownStopPlatform()
{
  const bool owned = mayPublishSetpoint();
  revokeControl("Emergency stop");
  if (owned) {
    PX4publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LOITER_UNLIM);
  }
}

void PixhawkPlatform::resetTrajectorySetpoint()
{
  px4_trajectory_setpoint_.position[0] = NAN;
  px4_trajectory_setpoint_.position[1] = NAN;
  px4_trajectory_setpoint_.position[2] = NAN;

  px4_trajectory_setpoint_.velocity[0] = NAN;
  px4_trajectory_setpoint_.velocity[1] = NAN;
  px4_trajectory_setpoint_.velocity[2] = NAN;

  px4_trajectory_setpoint_.yaw = NAN;
  px4_trajectory_setpoint_.yawspeed = NAN;

  px4_trajectory_setpoint_.acceleration = std::array<float, 3>{NAN, NAN, NAN};
  px4_trajectory_setpoint_.jerk = std::array<float, 3>{NAN, NAN, NAN};
}

void PixhawkPlatform::externalOdomCb(const geometry_msgs::msg::TwistStamped::SharedPtr _twist_msg)
{
  try {
    auto [pose_msg, twist_msg] = tf_handler_->getState(
      *_twist_msg, base_link_frame_id_,
      odom_frame_id_, base_link_frame_id_);

    odometry_msg_.header.stamp = twist_msg.header.stamp;
    odometry_msg_.header.frame_id = pose_msg.header.frame_id;   // LOCAL_FRAME_FLU
    odometry_msg_.child_frame_id = twist_msg.header.frame_id;   // BODY_FRAME_FLU
    odometry_msg_.pose.pose = pose_msg.pose;
    odometry_msg_.twist.twist = twist_msg.twist;
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(this->get_logger(), "Could not get transform: %s", ex.what());
  }
  return;
}

/** -----------------------------------------------------------------*/
/** ------------------------- PX4 FUNCTIONS -------------------------*/
/** -----------------------------------------------------------------*/

/**
 * @brief Send a command to Arm the vehicle
 */
void PixhawkPlatform::PX4arm()
{
  PX4publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);
  RCLCPP_DEBUG(this->get_logger(), "Arm command send");
}

/**
 * @brief Send a command to Disarm the vehicle
 */
void PixhawkPlatform::PX4disarm()
{
  PX4publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0);
  RCLCPP_DEBUG(this->get_logger(), "Disarm command send");
}

/**
 * @brief Publish the offboard control mode.
 *
 */
void PixhawkPlatform::PX4publishOffboardControlMode()
{
  PX4publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
  RCLCPP_DEBUG(this->get_logger(), "OFFBOARD mode enabled");
}

/**
 * @brief Publish a trajectory setpoint
 */
void PixhawkPlatform::PX4publishTrajectorySetpoint()
{
  if (!mayPublishSetpoint()) {return;}
  px4_trajectory_setpoint_.timestamp = now().nanoseconds() / 1000;
  px4_trajectory_setpoint_pub_->publish(px4_trajectory_setpoint_);
  publishHeartbeat();
}

/**
 * @brief Publish vehicle commands
 * @param command   Command code (matches VehicleCommand and MAVLink MAV_CMD
 * codes)
 * @param param1    Command parameter 1
 * @param param2    Command parameter 2
 */
void PixhawkPlatform::PX4publishVehicleCommand(uint16_t command, float param1, float param2)
{
  px4_msgs::msg::VehicleCommand msg{};
  // msg.timestamp        = timestamp_.load();
  msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
  msg.param1 = param1;
  msg.param2 = param2;
  msg.command = command;
  msg.target_system = target_system_id_;
  msg.target_component = 1;
  msg.source_system = 1;
  msg.source_component = 1;
  msg.from_external = true;

  px4_vehicle_command_pub_->publish(msg);
}

/// @brief See documentation: https://docs.px4.io/v1.13/en/msg_docs/vehicle_odometry.html
void PixhawkPlatform::PX4publishVisualOdometry()
{
  // Position in meters. Frame of reference defined by local_frame
  px4_visual_odometry_msg_.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_FRD;
  // FLU --> FRD
  px4_visual_odometry_msg_.position[0] = odometry_msg_.pose.pose.position.x;
  px4_visual_odometry_msg_.position[1] = -odometry_msg_.pose.pose.position.y;
  px4_visual_odometry_msg_.position[2] = -odometry_msg_.pose.pose.position.z;

  // Quaternion rotation from FRD body frame to refernce frame
  Eigen::Quaterniond q_baselink(
    odometry_msg_.pose.pose.orientation.w, odometry_msg_.pose.pose.orientation.x,
    odometry_msg_.pose.pose.orientation.y, odometry_msg_.pose.pose.orientation.z);
  // BASELINK --> AIRCRAFT (FLU --> FRD)

  // TODO(miferco97): px4_ros_com done

  Eigen::Quaterniond q_aircraft = q_baselink * q_baselink_to_aircraft_.inverse();
  // Eigen::Quaterniond q_aircraft =
  // px4_ros_com::frame_transforms::transform_orientation(q_baselink,
  // px4_ros_com::frame_transforms::StaticTF::BASELINK_TO_AIRCRAFT);

  px4_visual_odometry_msg_.q[0] = q_aircraft.w();
  px4_visual_odometry_msg_.q[1] = q_aircraft.x();
  px4_visual_odometry_msg_.q[2] = q_aircraft.y();
  px4_visual_odometry_msg_.q[3] = q_aircraft.z();

  // Velocity in meters/sec. Frame of reference defined by velocity_frame variable.
  px4_visual_odometry_msg_.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_BODY_FRD;
  // FLU --> FRD
  px4_visual_odometry_msg_.velocity[0] = odometry_msg_.twist.twist.linear.x;
  px4_visual_odometry_msg_.velocity[1] = -odometry_msg_.twist.twist.linear.y;
  px4_visual_odometry_msg_.velocity[2] = -odometry_msg_.twist.twist.linear.z;

  // Angular rate in body-fixed frame (rad/s).
  // FLU --> FRD
  px4_visual_odometry_msg_.angular_velocity[0] = odometry_msg_.twist.twist.angular.x;
  px4_visual_odometry_msg_.angular_velocity[1] = -odometry_msg_.twist.twist.angular.y;
  px4_visual_odometry_msg_.angular_velocity[2] = -odometry_msg_.twist.twist.angular.z;

  // px4_visual_odometry_msg_.timestamp = timestamp_.load();
  px4_visual_odometry_msg_.timestamp = this->get_clock()->now().nanoseconds() / 1000;
  px4_visual_odometry_pub_->publish(px4_visual_odometry_msg_);
}

/** -----------------------------------------------------------------*/
/** ---------------------- SUBSCRIBER CALLBACKS ---------------------*/
/** -----------------------------------------------------------------*/

void PixhawkPlatform::px4imuCallback(const px4_msgs::msg::SensorCombined::SharedPtr msg)
{
  auto timestamp = this->get_clock()->now();
  sensor_msgs::msg::Imu imu_msg;
  imu_msg.header.stamp = timestamp;
  imu_msg.header.frame_id = base_link_frame_id_;
  imu_msg.linear_acceleration.x = msg->accelerometer_m_s2[0];
  imu_msg.linear_acceleration.y = msg->accelerometer_m_s2[1];
  imu_msg.linear_acceleration.z = msg->accelerometer_m_s2[2];
  imu_msg.angular_velocity.x = msg->gyro_rad[0];
  imu_msg.angular_velocity.y = msg->gyro_rad[1];
  imu_msg.angular_velocity.z = msg->gyro_rad[2];

  imu_sensor_ptr_->updateData(imu_msg);
}

/// @brief See documentation: https://docs.px4.io/v1.13/en/msg_docs/vehicle_odometry.html
/// @param msg vehicle odometry
void PixhawkPlatform::px4odometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
{
  // Rate limit (odom_rate_hz): PX4 still sends 100 Hz; AS2's pose/twist/tf chain gets odom_rate_hz.
  // 0.9: PX4's timing jitter must not halve the rate again (100 Hz -> 50 Hz, not 33 Hz).
  if (odom_period_s_ > 0.0) {
    const auto t = SteadyClock::now();
    if (t - last_odom_pub_ < std::chrono::duration<double>(odom_period_s_ * 0.9)) {return;}
    last_odom_pub_ = t;
  }
  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp = this->get_clock()->now();
  odom_msg.header.frame_id = odom_frame_id_;
  odom_msg.child_frame_id = base_link_frame_id_;

  switch (msg->pose_frame) {
    case px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED:
    case px4_msgs::msg::VehicleOdometry::POSE_FRAME_FRD: {
        // as2 understand initial Forward as North, so LOCAL_FRD equals LOCAL_NED

        // Position in meters. Frame of reference defined by local_frame
        Eigen::Vector3d pos_ned(msg->position[0], msg->position[1], msg->position[2]);

        // TODO(miferco97): px4_ros_com done
        const Eigen::PermutationMatrix<3> ned_enu_reflection_xy(Eigen::Vector3i(1, 0, 2));
        const Eigen::DiagonalMatrix<double, 3> ned_enu_reflection_z(1, 1, -1);
        Eigen::Vector3d pos_enu = ned_enu_reflection_xy * (ned_enu_reflection_z * pos_ned);
        // Eigen::Vector3d pos_enu = px4_ros_com::frame_transforms::ned_to_enu_local_frame(pos_ned);

        odom_msg.pose.pose.position.x = pos_enu[0];
        odom_msg.pose.pose.position.y = pos_enu[1];
        odom_msg.pose.pose.position.z = pos_enu[2];

        // Quaternion rotation from FRD body frame to refernce frame (LOCAL_FRAME_NED)
        // q_offset Quaternion rotation from odometry reference frame to navigation frame
        Eigen::Quaterniond q_local_ned(msg->q[0], msg->q[1], msg->q[2], msg->q[3]);

        // TODO(miferco97): px4_ros_com
        Eigen::Quaterniond q_local_enu = q_ned_to_enu_ * q_local_ned;
        Eigen::Quaterniond q_flu = q_local_enu * q_aircraft_to_baselink_;

        // Eigen::Quaterniond q_local_enu =
        //     px4_ros_com::frame_transforms::ned_to_enu_orientation(q_local_ned);
        // // AIRCRAFT (FRD): BODY FRD --> BODY FLU
        // Eigen::Quaterniond q_flu =
        //     px4_ros_com::frame_transforms::aircraft_to_baselink_orientation(q_local_enu);

        odom_msg.pose.pose.orientation.w = q_flu.w();
        odom_msg.pose.pose.orientation.x = q_flu.x();
        odom_msg.pose.pose.orientation.y = q_flu.y();
        odom_msg.pose.pose.orientation.z = q_flu.z();
        break;
      }
    default:
      RCLCPP_ERROR(this->get_logger(), "Vehicle Odometry local frame not supported.");
      break;
  }

  // Velocity in meters/sec. Frame of reference defined by velocity_frame variable
  switch (msg->velocity_frame) {
    case px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED:
    case px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_FRD: {
        // Convert from NED to FLU
        Eigen::Vector3d vel_ned =
          Eigen::Vector3d(msg->velocity[0], msg->velocity[1], msg->velocity[2]);

        // TODO(miferco97): px4_ros_com done
        const Eigen::PermutationMatrix<3> ned_enu_reflection_xy(Eigen::Vector3i(1, 0, 2));
        const Eigen::DiagonalMatrix<double, 3> ned_enu_reflection_z(1, 1, -1);
        Eigen::Vector3d vel_enu = ned_enu_reflection_xy * (ned_enu_reflection_z * vel_ned);
        // Eigen::Vector3d vel_enu = px4_ros_com::frame_transforms::ned_to_enu_local_frame(vel_ned);

        Eigen::Quaterniond q_baselink(
          odom_msg.pose.pose.orientation.w, odom_msg.pose.pose.orientation.x,
          odom_msg.pose.pose.orientation.y, odom_msg.pose.pose.orientation.z);

        // TODO(miferco97): px4_ros_com done
        Eigen::Affine3d transformation(q_baselink.inverse());
        Eigen::Vector3d vel_flu = transformation * vel_enu;
        // Eigen::Vector3d vel_flu =
        //     px4_ros_com::frame_transforms::transform_frame(vel_enu, q_baselink.inverse());

        odom_msg.twist.twist.linear.x = vel_flu[0];
        odom_msg.twist.twist.linear.y = vel_flu[1];
        odom_msg.twist.twist.linear.z = vel_flu[2];
        break;
      }
    case px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_BODY_FRD: {
        // FRD --> FLU
        odom_msg.twist.twist.linear.x = msg->velocity[0];
        odom_msg.twist.twist.linear.y = -msg->velocity[1];
        odom_msg.twist.twist.linear.z = -msg->velocity[2];
        break;
      }
    default:
      RCLCPP_ERROR(this->get_logger(), "Vehicle Odometry velocity frame not supported.");
      break;
  }

  // Angular rate in body-fixed frame (rad/s): FRD --> FLU
  odom_msg.twist.twist.angular.x = msg->angular_velocity[0];
  odom_msg.twist.twist.angular.y = -msg->angular_velocity[1];
  odom_msg.twist.twist.angular.z = -msg->angular_velocity[2];

  odometry_raw_estimation_ptr_->updateData(odom_msg);
}

void PixhawkPlatform::px4VehicleControlModeCallback(
  const px4_msgs::msg::VehicleControlMode::SharedPtr msg)
{
  const bool last_arm_state = fc_armed_;
  const bool last_offboard_state = fc_offboard_;
  // Duplicate feedback cannot extend the timeout; a reboot invalidates the session.
  if (fc_seen_ && msg->timestamp == last_fc_timestamp_) {return;}
  if (fc_seen_ && msg->timestamp < last_fc_timestamp_) {revokeControl("FC restarted");}
  if (fc_seen_ && !fcStateFresh()) {revokeControl("FC feedback gap");}
  fc_seen_ = true;
  last_fc_timestamp_ = msg->timestamp;
  last_fc_state_ = SteadyClock::now();
  fc_armed_ = msg->flag_armed;
  fc_offboard_ = msg->flag_control_offboard_enabled;
  platform_info_msg_.connected = true;
  if (last_offboard_state && !fc_offboard_) {
    revokeControl("PX4 left Offboard: pilot or failsafe owns control");
  } else if (last_arm_state && !fc_armed_) {
    revokeControl("PX4 disarmed");
  } else if (offboard_session_ == Session::WAIT_CONFIRMATION && fc_offboard_) {
    offboard_session_ = Session::ACTIVE;
    session_started_ = SteadyClock::now();
    command_epoch_ns_ = now().nanoseconds();
    resetActuatorCommandMsgs();
    RCLCPP_INFO(get_logger(), "AERIXIS Offboard confirmed by PX4");
  }

  this->platform_info_msg_.armed = msg->flag_armed;
  this->platform_info_msg_.offboard = msg->flag_control_offboard_enabled;

  if (this->platform_info_msg_.offboard != last_offboard_state) {
    if (this->platform_info_msg_.offboard) {
      RCLCPP_INFO(this->get_logger(), "OFFBOARD_ENABLED");
    } else {
      RCLCPP_INFO(this->get_logger(), "OFFBOARD_DISABLED");
    }
  }

  if (this->platform_info_msg_.armed != last_arm_state) {
    if (this->platform_info_msg_.armed) {
      RCLCPP_INFO(this->get_logger(), "ARMING");
      this->handleStateMachineEvent(as2_msgs::msg::PlatformStateMachineEvent::ARM);
    } else {
      RCLCPP_INFO(this->get_logger(), "DISARMING");
      walkToDisarmed();
    }
  }

  // AERIXIS (2026-10-31): PX4 disarmed for 3 s while AS2 still says armed/taking off/flying/
  // EMERGENCY. Happens when PX4 refused or never received the arm (no armed -> disarmed edge
  // above): AS2 went ARM -> TAKING_OFF -> EMERGENCY and stayed there, so the drone could never be
  // reconciled or started again (SITL). 3 s leaves a normal arm request time to reach PX4.
  static rclcpp::Time disarmed_mismatch_since(0, 0, RCL_ROS_TIME);
  const bool mismatch = !this->platform_info_msg_.armed &&
    this->platform_info_msg_.status.state != as2_msgs::msg::PlatformStatus::DISARMED;
  if (!mismatch) {
    disarmed_mismatch_since = rclcpp::Time(0, 0, RCL_ROS_TIME);
  } else if (disarmed_mismatch_since.nanoseconds() == 0) {
    disarmed_mismatch_since = this->now();
  } else if ((this->now() - disarmed_mismatch_since).seconds() >= 3.0) {
    RCLCPP_WARN(
      this->get_logger(), "PX4 is disarmed but AS2 state was %d: resetting AS2 to DISARMED",
      this->platform_info_msg_.status.state);
    walkToDisarmed();
    disarmed_mismatch_since = rclcpp::Time(0, 0, RCL_ROS_TIME);
  }
}

void PixhawkPlatform::walkToDisarmed()
{
  // PX4 disarmed by itself (its own LAND/RTL finished, auto-disarm after landing, kill):
  // AS2 only accepts DISARM from LANDED (or EMERGENCY), so walk the state machine through its
  // normal transitions; each event is only accepted from its own state. Otherwise AS2 stays
  // FLYING and refuses the next arm and take-off.
  using Event = as2_msgs::msg::PlatformStateMachineEvent;
  const bool already = this->platform_info_msg_.status.state ==
    as2_msgs::msg::PlatformStatus::DISARMED;               // AS2 disarmed it itself
  if (!already && !this->handleStateMachineEvent(Event::DISARM)) {
    this->handleStateMachineEvent(Event::TOOK_OFF);   // from TAKING_OFF
    this->handleStateMachineEvent(Event::LAND);       // from FLYING
    this->handleStateMachineEvent(Event::LANDED);     // from LANDING
    this->handleStateMachineEvent(Event::DISARM);     // from LANDED
  }
}

void PixhawkPlatform::startGpsFormatCheck()
{
  // Ask PX4 for the field hash of vehicle_gps_position (SensorGps is not versioned and changed after
  // PX4 v1.16) and subscribe with the layout that matches: newest px4_msgs (1), PX4 v1.16 kept in
  // px4_msgs_old (2), otherwise the versioned VehicleGlobalPosition (0). Never decode a wrong layout.
  // No answer within 20 s (FC not connected yet / still booting): use the fallback meanwhile and keep
  // asking every 5 s; a later answer switches to the real topic (2026-11-16).
  uint32_t hash_new = 0, hash_old = 0;
  bool have_new = false, have_old = false;
  try {
    hash_new = px4_compat::messageHash("px4_msgs", "SensorGps");
    have_new = true;
  } catch (const std::exception & e) {
    RCLCPP_WARN(this->get_logger(), "PX4 format check: %s", e.what());
  }
  try {
    hash_old = px4_compat::messageHash("px4_msgs_old", "SensorGpsV116");
    have_old = true;
  } catch (const std::exception & e) {
    RCLCPP_WARN(this->get_logger(), "PX4 format check: %s", e.what());
  }
  px4_format_request_pub_ = this->create_publisher<px4_msgs::msg::MessageFormatRequest>(
    fmu_prefix_ + "/fmu/in/message_format_request", rclcpp::SensorDataQoS());
  px4_format_response_sub_ = this->create_subscription<px4_msgs::msg::MessageFormatResponse>(
    fmu_prefix_ + "/fmu/out/message_format_response", rclcpp::SensorDataQoS(),
    [this, have_new, have_old, hash_new, hash_old](
      const px4_msgs::msg::MessageFormatResponse::SharedPtr msg) {
      if (gps_decided_) {return;}
      std::string name;
      for (auto c : msg->topic_name) {
        if (c == 0) {break;}
        name += static_cast<char>(c);
      }
      if (name.substr(name.rfind('/') + 1) != "vehicle_gps_position") {return;}  // another question
      char hash[16];
      std::snprintf(hash, sizeof(hash), "%08x", msg->message_hash);
      if (!msg->success) {
        useGps(0, "PX4 does not know vehicle_gps_position");
      } else if (have_new && msg->message_hash == hash_new) {
        useGps(1, std::string("px4_msgs SensorGps, hash ") + hash);
      } else if (have_old && msg->message_hash == hash_old) {
        useGps(2, std::string("PX4 v1.16 SensorGps (px4_msgs_old), hash ") + hash);
      } else {
        useGps(0, std::string("unknown SensorGps format, hash ") + hash);
      }
    });
  px4_format_started_ = std::chrono::steady_clock::now();
  px4_format_timer_ = this->create_wall_timer(std::chrono::seconds(1), [this]() {
        if (gps_decided_) {return;}
        const auto now = std::chrono::steady_clock::now();
        if (!gps_waiting_ && now - px4_format_started_ > std::chrono::seconds(20)) {
          gps_waiting_ = true;
          useGps(0, "no answer from PX4 yet (still asking every 5 s)", false);
        }
        if (gps_waiting_ && now - px4_format_last_ask_ < std::chrono::seconds(5)) {return;}
        px4_format_last_ask_ = now;
        px4_msgs::msg::MessageFormatRequest request{};
        request.protocol_version = px4_msgs::msg::MessageFormatRequest::LATEST_PROTOCOL_VERSION;
        const std::string topic = "/fmu/out/vehicle_gps_position";
        for (size_t i = 0; i < topic.size() && i + 1 < request.topic_name.size(); ++i) {
          request.topic_name[i] = static_cast<std::decay_t<decltype(request.topic_name[0])>>(topic[i]);
        }
        px4_format_request_pub_->publish(request);
      });
}

void PixhawkPlatform::useGps(int layout, const std::string & reason, bool final)
{
  if (final) {
    gps_decided_ = true;
    if (px4_format_timer_) {px4_format_timer_->cancel();}
  }
  const std::string gps_topic = fmu_prefix_ + "/fmu/out/vehicle_gps_position";
  if (layout == 1) {
    px4_gps_sub_ = this->create_subscription<px4_msgs::msg::SensorGps>(
      gps_topic, rclcpp::SensorDataQoS(), [this](const px4_msgs::msg::SensorGps::SharedPtr m) {
        publishGps(m->fix_type > 2, m->latitude_deg, m->longitude_deg, m->altitude_ellipsoid_m, m->eph, m->epv);
      });
  } else if (layout == 2) {
    px4_gps_sub_ = this->create_subscription<px4_msgs_old::msg::SensorGpsV116>(
      gps_topic, rclcpp::SensorDataQoS(), [this](const px4_msgs_old::msg::SensorGpsV116::SharedPtr m) {
        publishGps(m->fix_type > 2, m->latitude_deg, m->longitude_deg, m->altitude_ellipsoid_m, m->eph, m->epv);
      });
  } else {
    const std::string topic = px4_compat::topicName<px4_msgs::msg::VehicleGlobalPosition>(
      fmu_prefix_ + "/fmu/out/vehicle_global_position");
    px4_gps_sub_ = this->create_subscription<px4_msgs::msg::VehicleGlobalPosition>(
      topic, rclcpp::SensorDataQoS(), [this](const px4_msgs::msg::VehicleGlobalPosition::SharedPtr m) {
        publishGps(m->lat_lon_valid && m->alt_valid, m->lat, m->lon, m->alt_ellipsoid, m->eph, m->epv);
      });
    RCLCPP_WARN(this->get_logger(), "GPS: %s -> using %s (EKF global position)", reason.c_str(),
      topic.c_str());
    return;
  }
  RCLCPP_INFO(this->get_logger(), "GPS: %s", reason.c_str());
}

void PixhawkPlatform::publishGps(
  bool fix, double latitude, double longitude, double altitude, float eph, float epv)
{
  // Reference:
  // https://github.com/PX4/PX4-Autopilot/blob/052adfbfd977abfad5b6f58d5404bba7dd209736/src/modules/mavlink/streams/GPS_RAW_INT.hpp#L58
  // https://github.com/mavlink/mavros/blob/b392c23add8781a67ac90915278fe41086fecaeb/mavros/src/plugins/global_position.cpp#L161
  sensor_msgs::msg::NavSatFix nav_sat_fix_msg;
  nav_sat_fix_msg.header.stamp = this->get_clock()->now();
  nav_sat_fix_msg.header.frame_id = "wgs84";
  nav_sat_fix_msg.status.status = fix ? sensor_msgs::msg::NavSatStatus::STATUS_FIX :
    sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
  nav_sat_fix_msg.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;  // DEFAULT
  // Degrees and metres (px4_msgs since v1.16; v1.14 used 1e-7 deg and mm).
  nav_sat_fix_msg.latitude = latitude;
  nav_sat_fix_msg.longitude = longitude;
  nav_sat_fix_msg.altitude = altitude;
  if (!std::isnan(eph) && !std::isnan(epv)) {
    // Position uncertainty --> Diagonal known
    nav_sat_fix_msg.position_covariance.fill(0.0);
    nav_sat_fix_msg.position_covariance[0] = std::pow(eph, 2);
    nav_sat_fix_msg.position_covariance[4] = std::pow(eph, 2);
    nav_sat_fix_msg.position_covariance[8] = std::pow(epv, 2);
    nav_sat_fix_msg.position_covariance_type =
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
  } else {
    nav_sat_fix_msg.position_covariance = {-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    nav_sat_fix_msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  }
  gps_sensor_ptr_->updateData(nav_sat_fix_msg);
}

void PixhawkPlatform::px4BatteryCallback(const px4_msgs::msg::BatteryStatus::SharedPtr msg)
{
  auto timestamp = this->get_clock()->now();

  sensor_msgs::msg::BatteryState battery_msg;
  battery_msg.header.stamp = timestamp;

  battery_msg.voltage = msg->voltage_v;
  battery_msg.temperature = msg->temperature;
  battery_msg.current = msg->current_a;
  battery_msg.charge = NAN;
  battery_msg.capacity = msg->capacity;
  battery_msg.design_capacity = NAN;  // not in px4_msgs release/1.16 BatteryStatus
  battery_msg.percentage = 100.0 * msg->remaining;
  // TODO(miferco97): config file with battery settings
  battery_msg.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
  battery_msg.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
  battery_msg.power_supply_technology =
    sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
  battery_msg.present = msg->connected;
  // battery_msg.cell_voltage = msg->voltage_cell_v;
  battery_msg.cell_voltage = {};
  battery_msg.cell_temperature = {};
  battery_msg.location = '0';
  battery_msg.serial_number = "";  // BatteryStatus v1 (PX4 after v1.16) has no serial number

  if (msg->warning >= 0) {
    RCLCPP_WARN_ONCE(this->get_logger(), "Battery warning #%d", msg->warning);
  }

  // if (msg->faults >= 0) {
  //   RCLCPP_ERROR_ONCE(this->get_logger(), "Battery error bitmask: %d",
  //   msg->faults);
  // }

  battery_sensor_ptr_->updateData(battery_msg);
}

bool PixhawkPlatform::getFlagSimulationMode()
{
  // TODO(miferco97): check if this is better than creating a variable to store the value
  return this->getParameter<bool>("use_sim_time");
}

}  // namespace as2_platform_pixhawk
