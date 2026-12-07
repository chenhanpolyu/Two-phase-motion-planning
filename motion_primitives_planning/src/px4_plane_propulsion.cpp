#include "px4_propeller_thrust.h"

#include <gazebo/common/Events.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/Wind.hh>
#include <gazebo/physics/World.hh>

namespace gazebo
{
class Px4PlanePropulsion : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr config) override
  {
    joint_ = model->GetJoint(config->Get<std::string>("joint_name"));
    if (joint_)
    {
      propeller_ = joint_->GetChild();
      airframe_ = joint_->GetParent();
    }
    slowdown_ = config->Get<double>("rotor_velocity_slowdown");
    torque_ratio_ = config->Get<double>("torque_per_thrust");
    thrust_ = {config->Get<double>("static_thrust_coefficient"), config->Get<double>("effective_pitch")};
    if (!propeller_ || !airframe_ || !thrust_.valid() ||
        !std::isfinite(slowdown_) || slowdown_ <= 0.0 ||
        !std::isfinite(torque_ratio_) || torque_ratio_ < 0.0)
    {
      gzerr << "Invalid PX4 Plane propulsion configuration for " << model->GetName() << '\n';
      return;
    }
    world_ = model->GetWorld();
    update_ = event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &) { ApplyForces(); });
  }

private:
  void ApplyForces()
  {
    // The stock motor plugin still drives the joint with PX4's commanded RPM.
    const double shaft_velocity = joint_->GetVelocity(0) * slowdown_;
    const auto axis = propeller_->WorldPose().Rot().RotateVector(ignition::math::Vector3d::UnitZ);
    const auto relative_air = propeller_->WorldLinearVel() - world_->Wind().WorldLinearVel(propeller_.get());
    const double thrust = thrust_.force(shaft_velocity, relative_air.Dot(axis));
    propeller_->AddForce(axis * thrust);
    airframe_->AddTorque(axis * -std::copysign(thrust * torque_ratio_, shaft_velocity));
  }

  Px4PropellerThrust thrust_{};
  double slowdown_{}, torque_ratio_{};
  physics::WorldPtr world_;
  physics::JointPtr joint_;
  physics::LinkPtr propeller_, airframe_;
  event::ConnectionPtr update_;
};

GZ_REGISTER_MODEL_PLUGIN(Px4PlanePropulsion)
}
