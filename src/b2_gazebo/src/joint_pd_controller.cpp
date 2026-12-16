// B2 关节 PD 控制器（Gazebo 插件，跑在物理步里，约 500 Hz）
//
// 为什么需要它：
//   ROS2 的 forward_command_controller 用 position 接口时是直接 SetPosition（运动学瞬移），
//   用 effort 接口时又要在 Python 节点里算 PD，控制频率只有 100~200 Hz，
//   相对 2 ms 的物理步存在明显相位滞后，一加增益就自激振荡。
//
//   本插件把 PD 放进 OnUpdate（每个物理步执行一次，500 Hz），Python 只负责
//   以 100~200 Hz 发布目标关节角，行为就和 ROS1 的 joint_position_controller 一致。
//
// 功能：
//   1. 订阅 /joint_targets（Float64MultiArray，12 个目标角，顺序同 JOINT_ORDER）
//   2. 每个物理步：tau = kp*(q_des - q) - kd*qd，限幅后 joint->SetForce
//   3. 以 100 Hz 发布 /joint_states（RViz 和后续算法都需要）
//
// SDF 参数：
//   <joints> 12 个关节名，按顺序</joints>
//   <kp> 80 </kp>  <kd> 3 </kd>  <max_torque> 120 </max_torque>
//   <rate> 100 </rate>（joint_states 发布频率）

#include <algorithm>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Model.hh>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace b2_gazebo
{

class JointPdController : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;

    if (sdf->HasElement("kp")) kp_ = sdf->Get<double>("kp");
    kp_hip_ = kp_thigh_ = kp_calf_ = kp_;
    if (sdf->HasElement("kp_hip")) kp_hip_ = sdf->Get<double>("kp_hip");
    if (sdf->HasElement("kp_thigh")) kp_thigh_ = sdf->Get<double>("kp_thigh");
    if (sdf->HasElement("kp_calf")) kp_calf_ = sdf->Get<double>("kp_calf");
    if (sdf->HasElement("kd")) kd_ = sdf->Get<double>("kd");
    if (sdf->HasElement("ki")) ki_ = sdf->Get<double>("ki");
    if (sdf->HasElement("max_torque")) max_torque_ = sdf->Get<double>("max_torque");
    if (sdf->HasElement("rate")) pub_rate_ = sdf->Get<double>("rate");
    if (sdf->HasElement("kinematic_mode")) {
      kinematic_mode_ = sdf->Get<bool>("kinematic_mode");
    }
    if (sdf->HasElement("force_mode")) force_mode_ = sdf->Get<bool>("force_mode");
    if (sdf->HasElement("kp_force")) kp_force_ = sdf->Get<double>("kp_force");
    if (sdf->HasElement("kp_cart")) kp_cart_ = sdf->Get<double>("kp_cart");
    if (sdf->HasElement("kd_cart")) kd_cart_ = sdf->Get<double>("kd_cart");
    if (sdf->HasElement("max_foot_force")) max_foot_force_ = sdf->Get<double>("max_foot_force");
    if (sdf->HasElement("body_mass")) body_mass_ = sdf->Get<double>("body_mass");
    if (sdf->HasElement("feedforward")) ff_ = sdf->Get<bool>("feedforward");
    if (sdf->HasElement("ff_sign")) ff_sign_ = sdf->Get<double>("ff_sign");
    if (sdf->HasElement("ff_ratio")) ff_ratio_ = sdf->Get<double>("ff_ratio");

    if (sdf->HasElement("joint_list")) {
      std::istringstream ss(sdf->Get<std::string>("joint_list"));
      std::string name;
      while (ss >> name) {
        joints_.push_back(name);
      }
    }

    for (const auto & name : joints_) {
      auto j = model_->GetJoint(name);
      if (!j) {
        gzerr << "[joint_pd] 找不到关节: " << name << std::endl;
      }
      joint_ptrs_.push_back(j);
    }
    n_ = joint_ptrs_.size();

    target_.assign(n_, 0.0);
    integ_.assign(n_, 0.0);
    q_.assign(n_, 0.0);
    qd_.assign(n_, 0.0);

    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    node_ = std::make_shared<rclcpp::Node>("b2_joint_pd");
    sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/joint_targets", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() != n_) {
          return;
        }
        for (size_t i = 0; i < n_; ++i) {
          target_[i] = msg->data[i];
        }
      });
    js_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
      "/joint_states", 10);
    leg_sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/leg_cmd", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() != 16) {
          return;
        }
        for (size_t i = 0; i < 16; ++i) {
          leg_cmd_[i] = msg->data[i];
        }
        leg_cmd_ok_ = true;
      });

    // 运行时可调参数（便于在线整定，不用重编）
    node_->declare_parameter("kp", kp_);
    node_->declare_parameter("kp_hip", kp_hip_);
    node_->declare_parameter("kp_thigh", kp_thigh_);
    node_->declare_parameter("kp_calf", kp_calf_);
    node_->declare_parameter("kd", kd_);
    node_->declare_parameter("ki", ki_);
    node_->declare_parameter("max_torque", max_torque_);
    node_->declare_parameter("ff_ratio", ff_ratio_);
    node_->declare_parameter("ff_sign", ff_sign_);
    node_->declare_parameter("body_mass", body_mass_);
    node_->declare_parameter("force_mode", force_mode_);
    node_->declare_parameter("kinematic_mode", kinematic_mode_);
    node_->declare_parameter("kp_force", kp_force_);
    node_->declare_parameter("kp_cart", kp_cart_);
    node_->declare_parameter("kd_cart", kd_cart_);
    node_->declare_parameter("max_foot_force", max_foot_force_);

    last_pub_ = gazebo::common::Time::Zero;
    update_conn_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&JointPdController::OnUpdate, this, std::placeholders::_1));

    RCLCPP_INFO(node_->get_logger(),
      "b2_joint_pd 已加载：%zu 个关节, kp=%.0f kd=%.1f max=%.0f N·m",
      n_, kp_, kd_, max_torque_);
  }

private:
  void OnUpdate(const gazebo::common::UpdateInfo & info)
  {
    // 处理 ROS 回调（订阅 /joint_targets、参数服务）——节点没有独立执行器，
    // 必须在物理回调里 spin_some，否则指令永远收不到。
    rclcpp::spin_some(node_);

    // ---- 每步刷新运行时参数 ----
    kp_hip_ = node_->get_parameter("kp_hip").as_double();
    kp_thigh_ = node_->get_parameter("kp_thigh").as_double();
    kp_calf_ = node_->get_parameter("kp_calf").as_double();
    kd_ = node_->get_parameter("kd").as_double();
    ki_ = node_->get_parameter("ki").as_double();
    max_torque_ = node_->get_parameter("max_torque").as_double();
    ff_ratio_ = node_->get_parameter("ff_ratio").as_double();
    ff_sign_ = node_->get_parameter("ff_sign").as_double();
    body_mass_ = node_->get_parameter("body_mass").as_double();
    force_mode_ = node_->get_parameter("force_mode").as_bool();
    kinematic_mode_ = node_->get_parameter("kinematic_mode").as_bool();
    kp_force_ = node_->get_parameter("kp_force").as_double();
    kp_cart_ = node_->get_parameter("kp_cart").as_double();
    kd_cart_ = node_->get_parameter("kd_cart").as_double();
    max_foot_force_ = node_->get_parameter("max_foot_force").as_double();

    // ---- 先读状态 ----
    for (size_t i = 0; i < n_; ++i) {
      if (!joint_ptrs_[i]) {
        continue;
      }
      q_[i] = joint_ptrs_[i]->Position(0);
      qd_[i] = joint_ptrs_[i]->GetVelocity(0);
    }

    // ---- 重力前馈：每条腿承担 m*g/4，用 J^T 换成大腿/小腿力矩 ----
    // 关节顺序为 (hip, thigh, calf) x 4；hip 轴为 x，竖直力对它无力矩。
    std::vector<double> ff(n_, 0.0);
    if (ff_ && n_ >= 12) {
      // 按实测姿态做载荷分配：机身一有俯仰/横滚，负载就偏到一侧，
      // 均分前馈会让那一侧下沉 -> 足端脱离接触 -> 步态失效。
      const auto pose = model_->WorldPose();
      const double roll = pose.Rot().Roll();
      const double pitch = pose.Rot().Pitch();
      const double h = std::max(0.1, pose.Pos().Z());
      const double HX = 0.33;   // 前后足端半距
      const double HY = 0.19;   // 左右足端半距
      const double base_fz = ff_sign_ * ff_ratio_ * body_mass_ * 9.81 / 4.0;

      for (size_t leg = 0; leg < 4; ++leg) {
        // leg 顺序：FL, FR, RL, RR
        const double sx = (leg < 2) ? 1.0 : -1.0;      // 前 +1 / 后 -1
        const double sy = (leg % 2 == 0) ? 1.0 : -1.0; // 左 +1 / 右 -1
        double w = (0.5 + sx * (h * pitch) / (2.0 * HX)) *
                   (0.5 + sy * (h * roll) / (2.0 * HY));
        w *= 4.0;                                       // 归一：四腿和为 4
        w = std::clamp(w, 0.2, 1.8);
        const double fz = base_fz * w;

        const size_t b = leg * 3;
        const double a1 = 0.9 + q_[b + 1];
        const double a2 = -0.9 + q_[b + 2];
        ff[b + 1] = leg_len_ * std::sin(a1) * fz;
        ff[b + 2] = leg_len_ * std::sin(a2) * fz;
      }
    }

    // ---- 力控模式：支撑腿按"足端速度跟随"出力，摆动腿走笛卡尔 PD ----
    // /leg_cmd 每腿 4 个数：[stance(0/1), vx_des, x_des, z_des] × 4 条腿
    if (force_mode_ && n_ >= 12 && leg_cmd_ok_) {
      for (size_t leg = 0; leg < 4; ++leg) {
        const size_t b = leg * 3;
        const double a1 = 0.9 + q_[b + 1];
        const double a2 = -0.9 + q_[b + 2];

        // 足端位置与速度（髋系，x 前 z 下）
        const double px = -leg_len_ * (std::sin(a1) + std::sin(a2));
        const double pz = -leg_len_ * (std::cos(a1) + std::cos(a2));
        const double j00 = -leg_len_ * std::cos(a1);
        const double j01 = -leg_len_ * std::cos(a2);
        const double j10 = leg_len_ * std::sin(a1);
        const double j11 = leg_len_ * std::sin(a2);
        const double vfx = j00 * qd_[b + 1] + j01 * qd_[b + 2];
        const double vfz = j10 * qd_[b + 1] + j11 * qd_[b + 2];

        const bool stance = leg_cmd_[leg * 4] > 0.5;
        const double vx_des = leg_cmd_[leg * 4 + 1];
        const double x_des = leg_cmd_[leg * 4 + 2];
        const double z_des = leg_cmd_[leg * 4 + 3];

        double fx, fz;
        if (stance) {
          // 足端相对机身向后扒：速度闭环出力；
          // 竖直力由上层（trot_ik）算好的支撑力给，腿真正承重
          fx = kp_force_ * (vx_des - vfx);
          fz = leg_cmd_[leg * 4 + 2];
        } else {
          // 摆动相：笛卡尔 PD 跟踪落点
          fx = kp_cart_ * (x_des - px) - kd_cart_ * vfx;
          fz = kp_cart_ * (z_des - pz) - kd_cart_ * vfz;
        }

        const double nf = std::hypot(fx, fz);
        if (nf > max_foot_force_) {
          fx *= max_foot_force_ / nf;
          fz *= max_foot_force_ / nf;
        }

        // 关节姿态 PD（撑住站姿，承担主要支撑力）+ 足端力（推进）
        const double t1 = j00 * fx + j10 * fz
                        + kp_thigh_ * (0.0 - q_[b + 1]) - kd_ * qd_[b + 1];
        const double t2 = j01 * fx + j11 * fz
                        + kp_calf_ * (0.0 - q_[b + 2]) - kd_ * qd_[b + 2];
        // 髋关节（侧摆）不参与矢状面推力的，用 PD 保持 0，否则腿会侧向摊开
        if (joint_ptrs_[b]) {
          double th = kp_hip_ * (0.0 - q_[b]) - kd_ * qd_[b];
          joint_ptrs_[b]->SetForce(0, std::clamp(th, -max_torque_, max_torque_));
        }
        if (joint_ptrs_[b + 1]) {
          joint_ptrs_[b + 1]->SetForce(0,
            std::clamp(t1, -max_torque_, max_torque_));
        }
        if (joint_ptrs_[b + 2]) {
          joint_ptrs_[b + 2]->SetForce(0,
            std::clamp(t2, -max_torque_, max_torque_));
        }
      }
    } else {
      // ---- 运动学模式：直接把关节摆到目标角（不产生接触反力）----
    if (kinematic_mode_ && !force_mode_) {
      for (size_t i = 0; i < n_; ++i) {
        if (joint_ptrs_[i]) {
          joint_ptrs_[i]->SetPosition(0, std::clamp(target_[i], -2.8, 2.8));
        }
      }
      still_cnt_ = 0;
      if ((info.simTime - last_pub_).Double() >= 1.0 / pub_rate_) {
        last_pub_ = info.simTime;
        sensor_msgs::msg::JointState js;
        js.header.stamp = rclcpp::Time(
          static_cast<int64_t>(info.simTime.sec),
          static_cast<uint32_t>(info.simTime.nsec),
          RCL_ROS_TIME);
        js.name = joints_;
        js.position = q_;
        js.velocity = qd_;
        js_pub_->publish(js);
      }
      return;
    }

    // ---- PD + 前馈，只设一次力 ----
      for (size_t i = 0; i < n_; ++i) {
        if (!joint_ptrs_[i]) {
          continue;
        }
        const double kp = (i % 3 == 0) ? kp_hip_
                        : ((i % 3 == 1) ? kp_thigh_ : kp_calf_);
        const double err = target_[i] - q_[i];
      double tau = kp * err - kd_ * qd_[i] + ff[i];
      if (ki_ > 0.0) {
        integ_[i] += err * 0.002;                     // 物理步长 2 ms
        const double lim = max_torque_ / ki_;
        integ_[i] = std::clamp(integ_[i], -lim, lim);
        tau += ki_ * integ_[i];
      }
        tau = std::clamp(tau, -max_torque_, max_torque_);
        joint_ptrs_[i]->SetForce(0, tau);
      }
    }

    // ---- 按固定频率发布 joint_states ----
    if ((info.simTime - last_pub_).Double() < 1.0 / pub_rate_) {
      return;
    }
    last_pub_ = info.simTime;

    sensor_msgs::msg::JointState js;
    js.header.stamp = rclcpp::Time(
      static_cast<int64_t>(info.simTime.sec),
      static_cast<uint32_t>(info.simTime.nsec),
      RCL_ROS_TIME);
    js.name = joints_;
    js.position = q_;
    js.velocity = qd_;
    js_pub_->publish(js);
  }

  gazebo::physics::ModelPtr model_;
  gazebo::event::ConnectionPtr update_conn_;
  std::vector<gazebo::physics::JointPtr> joint_ptrs_;
  std::vector<std::string> joints_;
  size_t n_{0};

  std::vector<double> target_;
  std::vector<double> q_;
  std::vector<double> qd_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr leg_sub_;
  gazebo::common::Time last_pub_;

  double kp_{80.0};
  double kp_hip_{80.0};
  double kp_thigh_{80.0};
  double kp_calf_{80.0};
  double kd_{3.0};
  double ki_{0.0};
  std::vector<double> integ_;
  int still_cnt_{0};
  double max_torque_{120.0};
  double pub_rate_{100.0};
  double body_mass_{74.0};
  double leg_len_{0.35};
  bool ff_{true};
  bool force_mode_{false};
  bool kinematic_mode_{false};
  bool leg_cmd_ok_{false};
  double leg_cmd_[16] = {0.0};
  double kp_force_{120.0};
  double kp_cart_{700.0};
  double kd_cart_{25.0};
  double max_foot_force_{400.0};
  double ff_sign_{1.0};
  double ff_ratio_{1.0};
};

}  // namespace b2_gazebo

GZ_REGISTER_MODEL_PLUGIN(b2_gazebo::JointPdController)
