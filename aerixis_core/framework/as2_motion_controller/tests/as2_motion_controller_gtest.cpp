// Copyright 2024 Universidad Politécnica de Madrid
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
* @file as2_motion_controller_gtest.hpp
*
* A motion controller gtest
*
* @authors Rafael Perez-Segui
*/

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "as2_motion_controller/controller_manager.hpp"
#include "as2_core/utils/control_mode_utils.hpp"
#include "as2_core/names/topics.hpp"
#include "as2_core/names/services.hpp"
#include "as2_msgs/srv/set_control_mode.hpp"
#include "as2_msgs/srv/list_control_modes.hpp"
#include "as2_msgs/msg/platform_info.hpp"
#include "as2_msgs/msg/controller_info.hpp"
#include <thread>
#include <mutex>

std::shared_ptr<controller_manager::ControllerManager> getControllerManagerNode(
  const std::string plugin_name,
  const std::optional<std::string> & available_modes_config_file = std::nullopt)
{
  const std::string & name_space = "test_as2_motion_controller";
  const std::string package_path =
    ament_index_cpp::get_package_share_directory("as2_motion_controller");
  const std::string state_estimator_config_file = package_path +
    "/config/motion_controller_default.yaml";
  const std::string plugin_config_file = package_path + "/plugins/" + plugin_name +
    "/config/controller_default.yaml";
  const std::string available_modes = !available_modes_config_file.has_value() ?
    package_path + "/plugins/" + plugin_name + "/config/available_modes.yaml" :
    available_modes_config_file.value();

  std::vector<std::string> node_args = {
    "--ros-args",
    "-r",
    "__ns:=/" + name_space,
    "-p",
    "namespace:=" + name_space,
    "-p",
    "plugin_name:=" + plugin_name,
    "--params-file",
    state_estimator_config_file,
    "--params-file",
    plugin_config_file,
  };

  auto node_options = rclcpp::NodeOptions();
  node_options.arguments(node_args);
  node_options.parameter_overrides(
  {
    rclcpp::Parameter("plugin_available_modes_config_file", available_modes),
  });

  return std::make_shared<controller_manager::ControllerManager>(node_options);
}

TEST(As2MotionControllerGTest, PluginLoadDifferentialFlatnessController) {
  EXPECT_NO_THROW(getControllerManagerNode("differential_flatness_controller"));
  auto node = getControllerManagerNode("differential_flatness_controller");

  // Spin the node
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin_some();
}

TEST(As2MotionControllerGTest, PluginLoadPidSpeedController) {
  EXPECT_NO_THROW(getControllerManagerNode("pid_speed_controller"));
  auto node = getControllerManagerNode("pid_speed_controller");

  // Spin the node
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin_some();
}

TEST(As2MotionControllerGTest, PluginLoadWithDefaultModesSearch) {
  EXPECT_NO_THROW(getControllerManagerNode("pid_speed_controller", std::string("")));
}

TEST(As2MotionControllerGTest, IgnoresUnrelatedYamlNextToAvailableModes) {
  const auto temp_dir = std::filesystem::temp_directory_path() /
    ("as2_motion_controller_test_" + std::to_string(
      std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(temp_dir);

  const auto available_modes = temp_dir / "available_modes.yaml";
  std::ofstream(available_modes) <<
    "input_control_modes:\n"
    "  - 0b01100000\n"
    "output_control_modes:\n"
    "  - 0b01000100\n";
  std::ofstream(temp_dir / "unrelated.yaml") << "invalid: [\n";

  testing::internal::CaptureStderr();
  EXPECT_NO_THROW(getControllerManagerNode("pid_speed_controller", available_modes.string()));
  const auto logs = testing::internal::GetCapturedStderr();

  EXPECT_NE(logs.find("POSITION YAW_ANGLE"), std::string::npos);
  EXPECT_NE(logs.find("SPEED YAW_SPEED"), std::string::npos);

  std::filesystem::remove_all(temp_dir);
}

TEST(As2MotionControllerGTest, WarnsWhenThePluginDeclaresAnIgnoredMode) {
  // Old configuration files list HOVER and UNSET as plugin modes; neither is
  // used, so the user has to be told instead of believing they declare one.
  const auto temp_dir = std::filesystem::temp_directory_path() /
    ("as2_motion_controller_hover_test_" + std::to_string(
      std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(temp_dir);

  const auto available_modes = temp_dir / "available_modes.yaml";
  std::ofstream(available_modes) <<
    "input_control_modes:\n"
    "  - 0b00000000\n"
    "  - 0b00010000\n"
    "  - 0b01100000\n"
    "output_control_modes:\n"
    "  - 0b01000100\n";

  testing::internal::CaptureStderr();
  EXPECT_NO_THROW(getControllerManagerNode("pid_speed_controller", available_modes.string()));
  const auto logs = testing::internal::GetCapturedStderr();

  EXPECT_NE(logs.find("HOVER is declared as a plugin input control mode"), std::string::npos);
  EXPECT_NE(logs.find("UNSET is declared as a plugin input control mode"), std::string::npos);

  std::filesystem::remove_all(temp_dir);
}

// 2026-11-20, real drone: every mission after the first one disarmed during takeoff. After a disarm the
// controller forgot its mode internally but kept REPORTING it on controller/info, so the next takeoff saw
// "already POSITION", never asked again, and the controller sent nothing. It must report UNSET after a reset.
TEST(As2MotionControllerGTest, ReportedModeIsClearedWhenDisarmed) {
  using as2_msgs::msg::ControlMode;
  const std::string ns = "/test_as2_motion_controller/";
  auto controller = getControllerManagerNode("pid_speed_controller");
  auto fake = std::make_shared<rclcpp::Node>("fake_platform_mode_reset");

  auto mask = [](int8_t mode, int8_t yaw) {
      ControlMode m; m.control_mode = mode; m.yaw_mode = yaw;
      return as2::control_mode::convertAS2ControlModeToUint8t(m);
    };
  std::vector<uint8_t> platform_modes;
  for (int8_t mode : {ControlMode::POSITION, ControlMode::SPEED}) {
    for (int8_t yaw : {ControlMode::YAW_ANGLE, ControlMode::YAW_SPEED}) {
      platform_modes.push_back(mask(mode, yaw));
    }
  }
  auto list_srv = fake->create_service<as2_msgs::srv::ListControlModes>(
    ns + as2_names::services::platform::list_control_modes,
    [platform_modes](const std::shared_ptr<as2_msgs::srv::ListControlModes::Request>,
    std::shared_ptr<as2_msgs::srv::ListControlModes::Response> res) {
      res->control_modes = platform_modes;
    });
  auto set_srv = fake->create_service<as2_msgs::srv::SetControlMode>(
    ns + as2_names::services::platform::set_platform_control_mode,
    [](const std::shared_ptr<as2_msgs::srv::SetControlMode::Request>,
    std::shared_ptr<as2_msgs::srv::SetControlMode::Response> res) {res->success = true;});
  auto info_pub = fake->create_publisher<as2_msgs::msg::PlatformInfo>(
    ns + as2_names::topics::platform::info, as2_names::topics::platform::qos);
  std::mutex lock;
  std::optional<as2_msgs::msg::ControllerInfo> last_info;
  auto info_sub = fake->create_subscription<as2_msgs::msg::ControllerInfo>(
    ns + as2_names::topics::controller::info, as2_names::topics::controller::qos_info,
    [&](const as2_msgs::msg::ControllerInfo::SharedPtr msg) {
      std::lock_guard<std::mutex> guard(lock); last_info = *msg;
    });

  rclcpp::executors::MultiThreadedExecutor controller_exec, fake_exec;
  controller_exec.add_node(controller);
  fake_exec.add_node(fake);
  std::thread t1([&]() {controller_exec.spin();});
  std::thread t2([&]() {fake_exec.spin();});
  auto publish_platform = [&](bool armed, bool offboard) {
      as2_msgs::msg::PlatformInfo info; info.connected = true; info.armed = armed; info.offboard = offboard;
      for (int i = 0; i < 5; ++i) {info_pub->publish(info); std::this_thread::sleep_for(std::chrono::milliseconds(60));}
    };
  auto reported_mode = [&](int8_t expected) {
      for (int i = 0; i < 60; ++i) {
        {
          std::lock_guard<std::mutex> guard(lock);
          if (last_info && last_info->input_control_mode.control_mode == expected) {return true;}
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      return false;
    };

  publish_platform(true, true);                         // armed in Offboard, as in a takeoff
  auto client = fake->create_client<as2_msgs::srv::SetControlMode>(
    ns + as2_names::services::controller::set_control_mode);
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
  auto request = std::make_shared<as2_msgs::srv::SetControlMode::Request>();
  request->control_mode.control_mode = ControlMode::POSITION;
  request->control_mode.yaw_mode = ControlMode::YAW_ANGLE;
  auto future = client->async_send_request(request);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  ASSERT_TRUE(future.get()->success);
  EXPECT_TRUE(reported_mode(ControlMode::POSITION)) << "controller does not report the mode it set";

  publish_platform(false, true);                        // disarmed (mission end, abort, arm test)
  EXPECT_TRUE(reported_mode(ControlMode::UNSET))
    << "after a disarm the controller still reports the old mode: the next takeoff never asks for it again";

  controller_exec.cancel(); fake_exec.cancel(); t1.join(); t2.join();
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
