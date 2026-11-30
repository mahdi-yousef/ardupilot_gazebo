#include <cmath>
#include <memory>
#include <string>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <sdf/Element.hh>

namespace tarot
{
class FittedRotor final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate
{
  public: void Configure(const gz::sim::Entity &model,
      const std::shared_ptr<const sdf::Element> &settings,
      gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override
  {
    auto sdf = settings->Clone();
    const auto links = gz::sim::entitiesFromScopedName(
        sdf->Get<std::string>("link_name"), ecm, model);
    const auto joints = gz::sim::entitiesFromScopedName(
        sdf->Get<std::string>("joint_name"), ecm, model);
    if (links.size() != 1 || joints.size() != 1)
    {
      gzerr << "FittedRotor requires one matching rotor link and joint\n";
      return;
    }
    link = *links.begin();
    joint = *joints.begin();
    thrustCoefficient = sdf->Get<double>("kf");
    torqueCoefficient = sdf->Get<double>("kq");
    if (!ecm.Component<gz::sim::components::JointVelocity>(joint))
      ecm.CreateComponent(joint, gz::sim::components::JointVelocity());
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &info,
      gz::sim::EntityComponentManager &ecm) override
  {
    if (info.paused || joint == gz::sim::kNullEntity)
      return;
    const auto *velocity = ecm.Component<gz::sim::components::JointVelocity>(joint);
    if (!velocity || velocity->Data().empty())
      return;
    const double omega = velocity->Data()[0];
    if (omega == 0.0)
      return;
    const double speedSquared = omega * omega;
    const auto axis = gz::sim::worldPose(link, ecm).Rot().RotateVector(
        gz::math::Vector3d::UnitZ);
    // Each Tarot rotor link is centered on its shaft. Apply air torque
    // only once; the driven joint transmits reaction to the airframe.
    gz::sim::Link(link).AddWorldWrench(ecm,
        axis * (thrustCoefficient * speedSquared),
        axis * (-torqueCoefficient * omega * std::abs(omega)));
  }

  private: gz::sim::Entity joint{gz::sim::kNullEntity};
  private: gz::sim::Entity link{gz::sim::kNullEntity};
  private: double thrustCoefficient{0};
  private: double torqueCoefficient{0};
};
}

GZ_ADD_PLUGIN(tarot::FittedRotor, gz::sim::System,
              tarot::FittedRotor::ISystemConfigure,
              tarot::FittedRotor::ISystemPreUpdate)
