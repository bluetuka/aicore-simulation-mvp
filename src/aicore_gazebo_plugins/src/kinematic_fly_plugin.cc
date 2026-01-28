#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Pose3.hh>
#include <cmath>
#include <string>

namespace gazebo
{
class KinematicFlyPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    start_pose_ = model_->WorldPose();

    // Optional params
    if (sdf && sdf->HasElement("radius"))  radius_  = sdf->Get<double>("radius");
    if (sdf && sdf->HasElement("omega"))   omega_   = sdf->Get<double>("omega");   // rad/s
    if (sdf && sdf->HasElement("z_amp"))   z_amp_   = sdf->Get<double>("z_amp");
    if (sdf && sdf->HasElement("z_omega")) z_omega_ = sdf->Get<double>("z_omega");
    if (sdf && sdf->HasElement("phase"))   phase_   = sdf->Get<double>("phase");

    // Use sim time
    start_time_ = model_->GetWorld()->SimTime();

    update_conn_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&KinematicFlyPlugin::OnUpdate, this));
  }

private:
  void OnUpdate()
  {
    const auto t = (model_->GetWorld()->SimTime() - start_time_).Double();

    const double x = start_pose_.Pos().X() + radius_ * std::cos(omega_ * t + phase_);
    const double y = start_pose_.Pos().Y() + radius_ * std::sin(omega_ * t + phase_);
    const double z = start_pose_.Pos().Z() + z_amp_  * std::sin(z_omega_ * t + phase_);

    ignition::math::Pose3d pose = start_pose_;
    pose.Pos().Set(x, y, z);

    // Kinematic: teleport pose (perfect for minimal mobility demos)
    model_->SetWorldPose(pose);
  }

  physics::ModelPtr model_;
  ignition::math::Pose3d start_pose_;
  common::Time start_time_;
  event::ConnectionPtr update_conn_;

  double radius_  = 0.8;
  double omega_   = 0.6;   // rad/s
  double z_amp_   = 0.3;
  double z_omega_ = 1.2;   // rad/s
  double phase_   = 0.0;
};

GZ_REGISTER_MODEL_PLUGIN(KinematicFlyPlugin)
} // namespace gazebo
