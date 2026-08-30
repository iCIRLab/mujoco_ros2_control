#include "mujoco_ros2_control_plugins/mujoco_ros_interface_plugin.hpp"
#include <algorithm>

#include <pluginlib/class_list_macros.hpp>

namespace mujoco_ros2_control_plugins
{

bool MujocoRosInterfacePlugin::init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* /*data*/)
{
  node_ = node;
  logger_ = node_->get_logger().get_child("mujoco_ros_interface");

  // 토픽 이름은 ROS1 mujoco_ros 그대로 둔다.
  //
  // ⚠ MujocoSystemInterface 는 플러그인에 create_sub_node(plugin_name) 으로 만든
  // 서브노드를 넘긴다. 서브노드는 상대 이름 앞에 서브네임스페이스를 한 번 더 붙여서
  // "mujoco_ros/..." 가 /ns1/mujoco_ros_interface/mujoco_ros/... 로 어긋난다.
  // 절대 이름으로 박으면 이번엔 네임스페이스(ns1)가 통째로 빠진다.
  // -> get_namespace() (서브네임스페이스가 빠진 노드 네임스페이스) 를 직접 붙여
  //    /ns1/mujoco_ros/mujoco_ros_interface/... 로 맞춘다.
  const std::string ns = node_->get_namespace();
  auto topic = [&ns](const std::string& name) {
    return (ns == "/" ? "" : ns) + "/" + name;
  };

  // ⚠ 1kHz 상태/지령 토픽은 best-effort 여야 한다.
  //
  // 이 플러그인의 update() 는 MujocoSystemInterface::write(), 즉 controller_manager
  // RT 루프에서 불린다. RELIABLE 로 발행하면 구독자(phri_simul: 매 1ms 마다 HQP 를
  // 풀고 spin_some 한 번)가 못 따라갈 때 DDS writer 가 블록되고, 그대로 write() ->
  // 물리 스텝이 멈춘다. 그러면 sim_time 이 동결돼 컨트롤러의 궤적 시간이 안 흐른다.
  // ROS1 roscpp 는 큐가 넘치면 버렸다 — best-effort 가 그 성질에 대응한다.
  const auto rt_qos = rclcpp::SensorDataQoS();
  joint_state_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
      topic("mujoco_ros/mujoco_ros_interface/joint_states"), rt_qos);
  // robot_state_publisher 는 RELIABLE 로 구독하므로 여기만 기본 QoS 를 쓴다.
  // 컨트롤러가 뜨면 같은 토픽에 rviz URDF 이름으로 다시 발행하므로 이건 보조다.
  rsp_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
      topic("joint_states"), 1);
  sim_time_pub_ = node_->create_publisher<std_msgs::msg::Float32>(
      topic("mujoco_ros/mujoco_ros_interface/sim_time"), rt_qos);
  sim_command_pub_ = node_->create_publisher<std_msgs::msg::String>(
      topic("mujoco_ros/mujoco_ros_interface/sim_command_sim2con"), 1);

  joint_set_sub_ = node_->create_subscription<mujoco_ros2_control_msgs::msg::JointSet>(
      topic("mujoco_ros/mujoco_ros_interface/joint_set"), rt_qos,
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
      topic("mujoco_ros/mujoco_ros_interface/sim_run"), rt_qos, [](const std_msgs::msg::Bool::SharedPtr) {});

  sim_command_sub_ = node_->create_subscription<std_msgs::msg::String>(
      topic("mujoco_ros/mujoco_ros_interface/sim_command_con2sim"), 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (msg->data == "RESET" || msg->data == "INIT") {
          RCLCPP_INFO(logger_, "Controller handshake: %s", msg->data.c_str());
        }
      });

  command_.resize(model->nu, 0.0);

  // /mujoco_ros_interface/joint_states 는 MuJoCo 상태 전체를 모델 순서 그대로
  // 내보낸다. 컨트롤러(phri_simul)가 free joint 를 앞에 둔 ROS1 인덱스 규약으로
  // 읽기 때문이다 — position[7+i], velocity[6+i], effort[10+i].
  //
  // name 은 싣지 않는다. 이 토픽은 순전히 인덱스 계약으로 읽히고(읽는 쪽이 이름을
  // 보지 않는다), 1kHz 로 문자열 njnt 개를 직렬화하는 비용이 메시지에서 제일 크다.
  // 이름이 필요한 쪽(robot_state_publisher)은 아래 rsp_msg_ 로 받는다.
  joint_state_msg_.position.resize(model->nq);
  joint_state_msg_.velocity.resize(model->nv);
  joint_state_msg_.effort.resize(model->nv);

  // robot_state_publisher 는 이름과 값이 1:1 이어야 하므로 hinge joint 만 담는다.
  int n_jnt = 0;
  for (int i = 0; i < model->njnt; i++)
    if (model->jnt_type[i] != mjJNT_FREE) n_jnt++;
  rsp_msg_.name.resize(n_jnt);
  rsp_msg_.position.resize(n_jnt);
  rsp_msg_.velocity.resize(n_jnt);
  rsp_msg_.effort.resize(n_jnt);
  int idx = 0;
  for (int i = 0; i < model->njnt; i++) {
    if (model->jnt_type[i] != mjJNT_FREE)
      rsp_msg_.name[idx++] = std::string(model->names + model->name_jntadr[i]);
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
    const auto stamp = node_->get_clock()->now();

    joint_state_msg_.header.stamp = stamp;
    std::copy(data->qpos, data->qpos + model->nq, joint_state_msg_.position.begin());
    std::copy(data->qvel, data->qvel + model->nv, joint_state_msg_.velocity.begin());
    // effort 필드에 가속도를 싣는 것은 ROS1 브릿지 규약 그대로다.
    std::copy(data->qacc, data->qacc + model->nv, joint_state_msg_.effort.begin());
    joint_state_pub_->publish(joint_state_msg_);

    // robot_state_publisher 용은 1kHz 로 보낼 이유가 없다. launch 가 RSP 를 100Hz 로
    // 돌리므로 10틱마다 한 번만 보낸다 (RELIABLE 이라 1kHz 로 쏘면 부담도 크다).
    if (++rsp_decim_ >= 10) {
      rsp_decim_ = 0;
      rsp_msg_.header.stamp = stamp;
      int pub_idx = 0;
      for (int i = 0; i < model->njnt; i++) {
        if (model->jnt_type[i] != mjJNT_FREE) {
          rsp_msg_.position[pub_idx] = data->qpos[model->jnt_qposadr[i]];
          rsp_msg_.velocity[pub_idx] = data->qvel[model->jnt_dofadr[i]];
          rsp_msg_.effort[pub_idx]   = (pub_idx < model->nu) ? data->ctrl[pub_idx] : 0.0;
          pub_idx++;
        }
      }
      rsp_pub_->publish(rsp_msg_);
    }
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
