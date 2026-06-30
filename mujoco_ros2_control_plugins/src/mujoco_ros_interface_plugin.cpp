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
  rsp_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
      "/joint_states", 1);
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

  int n_jnt = 0;
  for (int i = 0; i < model->njnt; i++)
    if (model->jnt_type[i] != mjJNT_FREE) n_jnt++;
  joint_state_msg_.name.resize(n_jnt);
  joint_state_msg_.position.resize(n_jnt);
  joint_state_msg_.velocity.resize(n_jnt);
  joint_state_msg_.effort.resize(n_jnt);
  int idx = 0;
  for (int i = 0; i < model->njnt; i++) {
    if (model->jnt_type[i] != mjJNT_FREE)
      joint_state_msg_.name[idx++] = std::string(model->names + model->name_jntadr[i]);
  }

  RCLCPP_INFO(logger_, "MujocoRosInterfacePlugin initialized. nu=%d nq=%d nv=%d",
              model->nu, model->nq, model->nv);
  return true;
}

void MujocoRosInterfacePlugin::update(const mjModel* model, mjData* data)
{
  if (!reset_sent_) {
    auto msg = std_msgs::msg::String();
    msg.data = "RESET";
    sim_command_pub_->publish(msg);
    reset_sent_ = true;
  }

  {
    auto msg = std_msgs::msg::Float32();
    msg.data = static_cast<float>(data->time);
    sim_time_pub_->publish(msg);
  }

  {
    joint_state_msg_.header.stamp = node_->get_clock()->now();
    int pub_idx = 0;
    for (int i = 0; i < model->njnt; i++) {
      if (model->jnt_type[i] != mjJNT_FREE) {
        joint_state_msg_.position[pub_idx] = data->qpos[model->jnt_qposadr[i]];
        joint_state_msg_.velocity[pub_idx] = data->qvel[model->jnt_dofadr[i]];
        joint_state_msg_.effort[pub_idx]   = (pub_idx < model->nu) ? data->ctrl[pub_idx] : 0.0;
        pub_idx++;
      }
    }
    joint_state_pub_->publish(joint_state_msg_);
    rsp_pub_->publish(joint_state_msg_);
  }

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
  rsp_pub_.reset();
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
