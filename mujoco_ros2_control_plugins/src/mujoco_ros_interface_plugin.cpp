#include "mujoco_ros2_control_plugins/mujoco_ros_interface_plugin.hpp"
#include <pluginlib/class_list_macros.hpp>

namespace mujoco_ros2_control_plugins
{

bool MujocoRosInterfacePlugin::init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* /*data*/)
{
  node_ = node;
  logger_ = node_->get_logger().get_child("mujoco_ros_interface");

  joint_state_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
      "/mujoco_ros_interface/joint_states", 1);
  sim_time_pub_ = node_->create_publisher<std_msgs::msg::Float32>(
      "/mujoco_ros_interface/sim_time", 1);
  sim_command_pub_ = node_->create_publisher<std_msgs::msg::String>(
      "/mujoco_ros_interface/sim_command_sim2con", 1);

  joint_set_sub_ = node_->create_subscription<mujoco_ros2_control_msgs::msg::JointSet>(
      "/mujoco_ros_interface/joint_set", 1,
      [this](const mujoco_ros2_control_msgs::msg::JointSet::SharedPtr msg) {
        if (msg->mode == 1) {
          std::lock_guard<std::mutex> lock(command_mutex_);
          if ((int)msg->torque.size() == (int)command_.size()) {
            command_ = msg->torque;
            cmd_received_ = true;
          }
        }
      });

  sim_run_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/mujoco_ros_interface/sim_run", 1, [](const std_msgs::msg::Bool::SharedPtr) {});

  sim_command_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/mujoco_ros_interface/sim_command_con2sim", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (msg->data == "RESET" || msg->data == "INIT") {
          RCLCPP_INFO(logger_, "Controller handshake: %s", msg->data.c_str());
        }
      });

  command_.resize(model->nu, 0.0);

  // joint state 메시지 이름 세팅
  joint_state_msg_.name.resize(model->njnt);
  joint_state_msg_.position.resize(model->nq);
  joint_state_msg_.velocity.resize(model->nv);
  joint_state_msg_.effort.resize(model->nu);
  for (int i = 0; i < model->njnt; i++) {
    joint_state_msg_.name[i] = std::string(model->names + model->name_jntadr[i]);
  }

  RCLCPP_INFO(logger_, "MujocoRosInterfacePlugin initialized. nu=%d nq=%d nv=%d",
              model->nu, model->nq, model->nv);
  return true;
}

void MujocoRosInterfacePlugin::update(const mjModel* model, mjData* data)
{
  // 초기 RESET 핸드셰이크
  if (!reset_sent_) {
    auto msg = std_msgs::msg::String();
    msg.data = "RESET";
    sim_command_pub_->publish(msg);
    reset_sent_ = true;
  }

  // sim_time 퍼블리시
  {
    auto msg = std_msgs::msg::Float32();
    msg.data = static_cast<float>(data->time);
    sim_time_pub_->publish(msg);
  }

  // joint_states 퍼블리시 (qpos, qvel 직접 사용)
  {
    joint_state_msg_.header.stamp = node_->get_clock()->now();
    for (int i = 0; i < model->nq; i++)
      joint_state_msg_.position[i] = data->qpos[i];
    for (int i = 0; i < model->nv; i++)
      joint_state_msg_.velocity[i] = data->qvel[i];
    for (int i = 0; i < model->nu; i++)
      joint_state_msg_.effort[i] = data->ctrl[i];
    joint_state_pub_->publish(joint_state_msg_);
  }

  // 토크 커맨드 적용
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (cmd_received_) {
      for (int i = 0; i < model->nu; i++)
        data->ctrl[i] = command_[i];
    }
  }
}

void MujocoRosInterfacePlugin::cleanup()
{
  joint_state_pub_.reset();
  sim_time_pub_.reset();
  sim_command_pub_.reset();
  joint_set_sub_.reset();
  sim_run_sub_.reset();
  sim_command_sub_.reset();
  node_.reset();
}

}  // namespace mujoco_ros2_control_plugins

PLUGINLIB_EXPORT_CLASS(mujoco_ros2_control_plugins::MujocoRosInterfacePlugin,
                       mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
