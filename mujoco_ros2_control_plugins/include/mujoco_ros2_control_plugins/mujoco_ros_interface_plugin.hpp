#pragma once

#include <atomic>
#include <mutex>
#include <vector>

#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <mujoco_ros2_control_msgs/msg/joint_set.hpp>

#include "mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp"

namespace mujoco_ros2_control_plugins
{

class MujocoRosInterfacePlugin : public MuJoCoROS2ControlPluginBase
{
public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* data) override;
  void update(const mjModel* model, mjData* data) override;
  void cleanup() override;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_ = rclcpp::get_logger("MujocoRosInterfacePlugin");

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr rsp_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr sim_time_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr sim_command_pub_;

  rclcpp::Subscription<mujoco_ros2_control_msgs::msg::JointSet>::SharedPtr joint_set_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sim_run_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sim_command_sub_;

  // ROS1 mujoco_ros 계약: 전체 상태를 그대로 흘린다.
  //   position : qpos 전체 (free joint 7 + hinge …)
  //   velocity : qvel 전체 (free joint 6 + hinge …)
  //   effort   : qacc 전체 — ROS1 브릿지가 effort 필드에 가속도를 실어 보냈고,
  //              phri_simul 의 객체추정이 그걸 ddq 로 읽는다. 토크 아니다.
  sensor_msgs::msg::JointState joint_state_msg_;
  // robot_state_publisher 용 별도 메시지 — 이름/값 개수가 맞아야 해서
  // free joint 를 뺀 hinge joint 만 담는다.
  sensor_msgs::msg::JointState rsp_msg_;
  int rsp_decim_ = 0;
  std::vector<double> command_;
  std::mutex command_mutex_;
  bool cmd_received_ = false;
  bool reset_sent_ = false;
};

}  // namespace mujoco_ros2_control_plugins
