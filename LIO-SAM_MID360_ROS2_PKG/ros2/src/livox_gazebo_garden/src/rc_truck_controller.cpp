// RC monster truck 底盘控制器（Gazebo Garden 系统插件）
// 融合两种转向方式：
//   1) 前进/倒车时按阿克曼几何转动前轮，四轮差速驱动（外/内轮速度按转弯半径分配）
//   2) 低速(|vx| < skid_threshold)或原地时前轮回正，用左右轮速差实现差速转身（skid steer）
// 订阅 gz 话题 <topic>（默认 /cmd_vel，Twist），直接给转向关节与车轮关节下发速度指令。

#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/plugin/Register.hh>
#include <gz/plugin/Export.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/twist.pb.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace rc_truck
{
class GZ_PLUGIN_VISIBLE RcTruckController
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
      const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &_ecm,
      gz::sim::EventManager &) override
  {
    this->entity_ = _entity;

    if (_sdf->HasElement("topic"))
      this->topic_ = _sdf->Get<std::string>("topic");
    if (_sdf->HasElement("wheel_base"))
      this->wheelBase_ = _sdf->Get<double>("wheel_base");
    if (_sdf->HasElement("track_width"))
      this->trackWidth_ = _sdf->Get<double>("track_width");
    if (_sdf->HasElement("wheel_radius"))
      this->wheelRadius_ = _sdf->Get<double>("wheel_radius");
    if (_sdf->HasElement("max_steer_angle"))
      this->maxSteer_ = _sdf->Get<double>("max_steer_angle");
    if (_sdf->HasElement("max_linear"))
      this->maxLinear_ = _sdf->Get<double>("max_linear");
    if (_sdf->HasElement("max_angular"))
      this->maxAngular_ = _sdf->Get<double>("max_angular");
    if (_sdf->HasElement("steer_rate"))
      this->steerRate_ = _sdf->Get<double>("steer_rate");
    if (_sdf->HasElement("skid_threshold"))
      this->skidThreshold_ = _sdf->Get<double>("skid_threshold");
    if (_sdf->HasElement("cmd_timeout"))
      this->cmdTimeout_ = _sdf->Get<double>("cmd_timeout");

    auto collect = [&](const std::string &_tag, std::vector<std::string> &_out)
    {
      for (auto elem = _sdf->GetFirstElement(); elem;
           elem = elem->GetNextElement())
      {
        if (elem->GetName() == _tag)
          _out.push_back(elem->Get<std::string>());
      }
    };
    collect("steering_joint", this->steeringNames_);
    collect("wheel_joint", this->wheelNames_);

    if (this->steeringNames_.size() != 2 || this->wheelNames_.size() != 4)
    {
      gzerr << "[rc_truck_controller] 需要 2 个 steering_joint 和 4 个 wheel_joint\n";
      return;
    }

    gz::sim::Model model(this->entity_);
    for (const auto &name : this->steeringNames_)
    {
      gz::sim::Joint joint(model.JointByName(_ecm, name));
      if (!joint.Valid(_ecm))
      {
        gzerr << "[rc_truck_controller] 找不到转向关节: " << name << "\n";
        return;
      }
      joint.EnablePositionCheck(_ecm);
    }
    for (const auto &name : this->wheelNames_)
    {
      gz::sim::Joint joint(model.JointByName(_ecm, name));
      if (!joint.Valid(_ecm))
      {
        gzerr << "[rc_truck_controller] 找不到车轮关节: " << name << "\n";
        return;
      }
    }

    this->gzNode_.Subscribe<gz::msgs::Twist>(this->topic_,
        [this](const gz::msgs::Twist &_msg)
        {
          this->cmdVx_ = _msg.linear().x();
          this->cmdWz_ = _msg.angular().z();
          this->cmdAge_ = 0.0;
          this->hasCmd_ = true;
        });
    this->configured_ = true;
    gzmsg << "[rc_truck_controller] 已启动，订阅 " << this->topic_
          << " (wheelbase=" << this->wheelBase_
          << " track=" << this->trackWidth_
          << " r=" << this->wheelRadius_
          << " max_steer=" << this->maxSteer_ << ")\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->configured_ || _info.paused)
      return;

    const double dt = std::chrono::duration<double>(_info.dt).count();

    // 指令超时保护：长时间没有 /cmd_vel 就停车
    if (!this->hasCmd_ || this->cmdAge_ > this->cmdTimeout_)
    {
      this->cmdVx_ = 0.0;
      this->cmdWz_ = 0.0;
    }
    else
    {
      this->cmdAge_ += dt;
    }

    const double v = std::clamp(this->cmdVx_, -this->maxLinear_, this->maxLinear_);
    const double w = std::clamp(this->cmdWz_, -this->maxAngular_, this->maxAngular_);

    // 目标前轮转角与四轮目标线速度
    double steerTarget = 0.0;
    double vLeft = 0.0, vRight = 0.0;
    if (std::abs(v) < this->skidThreshold_)
    {
      // 原地/低速：前轮回正，差速转身
      steerTarget = 0.0;
      vLeft = v - w * this->trackWidth_ * 0.5;
      vRight = v + w * this->trackWidth_ * 0.5;
    }
    else
    {
      // 阿克曼：δ = atan(L * w / v)
      steerTarget = std::clamp(
          std::atan2(this->wheelBase_ * w, std::abs(v)), -this->maxSteer_, this->maxSteer_);
      if (v < 0.0)
        steerTarget = -steerTarget;
      const double tanD = std::tan(steerTarget);
      const double r = (std::abs(tanD) > 1e-6) ? this->wheelBase_ / tanD : 1e9;
      vLeft = v * (r - this->trackWidth_ * 0.5) / r;
      vRight = v * (r + this->trackWidth_ * 0.5) / r;
    }

    gz::sim::Model model(this->entity_);

    // 转向关节：按角速度伺服到目标转角
    const double kp = 12.0;
    for (size_t i = 0; i < this->steeringNames_.size(); ++i)
    {
      gz::sim::Joint joint(model.JointByName(_ecm, this->steeringNames_[i]));
      double cur = 0.0;
      auto pos = _ecm.Component<gz::sim::components::JointPosition>(joint.Entity());
      if (pos && !pos->Data().empty())
        cur = pos->Data()[0];
      // 左右前轮同向转角（阿克曼近似，未做内外轮差角）
      const double cmd = std::clamp(kp * (steerTarget - cur), -this->steerRate_, this->steerRate_);
      joint.SetVelocity(_ecm, {cmd});
    }

    // 车轮关节：wheel_joint 顺序约定为 左前 右前 左后 右后
    const double wLeft = vLeft / this->wheelRadius_;
    const double wRight = vRight / this->wheelRadius_;
    const double wheelCmds[4] = {wLeft, wRight, wLeft, wRight};
    for (size_t i = 0; i < 4; ++i)
    {
      gz::sim::Joint joint(model.JointByName(_ecm, this->wheelNames_[i]));
      joint.SetVelocity(_ecm, {wheelCmds[i]});
    }
  }

private:
  gz::sim::Entity entity_{gz::sim::kNullEntity};
  bool configured_{false};
  gz::transport::Node gzNode_;

  std::string topic_{"/cmd_vel"};
  std::vector<std::string> steeringNames_;
  std::vector<std::string> wheelNames_;

  double wheelBase_{0.36};
  double trackWidth_{0.32};
  double wheelRadius_{0.075};
  double maxSteer_{0.65};
  double maxLinear_{2.5};
  double maxAngular_{3.0};
  double steerRate_{8.0};
  double skidThreshold_{0.12};
  double cmdTimeout_{0.5};

  double cmdVx_{0.0};
  double cmdWz_{0.0};
  double cmdAge_{0.0};
  bool hasCmd_{false};
};
}  // namespace rc_truck

GZ_ADD_PLUGIN(rc_truck::RcTruckController,
  gz::sim::System,
  rc_truck::RcTruckController::ISystemConfigure,
  rc_truck::RcTruckController::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(rc_truck::RcTruckController, "rc_truck_controller")
