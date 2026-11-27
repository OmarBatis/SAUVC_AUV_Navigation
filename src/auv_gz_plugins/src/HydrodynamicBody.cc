// Copyright 2026 AUV Team. Apache-2.0.
//
// sauvc::HydrodynamicBody: buoyancy and drag for a small spherical body
// (payload ball, golf balls). The link keeps normal gravity; this system adds
//   F_b = rho * g * V_submerged                      (upward, world frame)
//   F_d = -(c_lin * v + 0.5 * rho * Cd * A * f * |v| v)   (relative to still water)
//   T_d = -c_ang * f * w
// where f is the submerged volume fraction of the sphere, so a ball that
// leaves the water loses buoyancy and drag progressively. No velocity or pose
// is ever written: motion results only from these forces, gravity, joints
// and contacts computed by the physics engine.
//
// SDF parameters (all optional except radius):
//   <link_name>link</link_name>
//   <radius>0.02</radius>            sphere radius [m]
//   <fluid_density>1000</fluid_density>
//   <surface_z>0</surface_z>         water surface height in world frame [m]
//   <drag_coefficient>0.47</drag_coefficient>
//   <linear_drag>0.0</linear_drag>   [N s / m]
//   <angular_drag>2e-5</angular_drag> [N m s / rad]

#include <algorithm>
#include <cmath>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>

namespace sauvc
{
class HydrodynamicBody : public gz::sim::System,
                         public gz::sim::ISystemConfigure,
                         public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override
  {
    this->model = gz::sim::Model(_entity);
    if (!this->model.Valid(_ecm))
    {
      gzerr << "HydrodynamicBody must be attached to a model.\n";
      return;
    }
    this->linkName = _sdf->Get<std::string>("link_name", "link").first;
    this->radius = _sdf->Get<double>("radius", 0.02).first;
    this->density = _sdf->Get<double>("fluid_density", 1000.0).first;
    this->surfaceZ = _sdf->Get<double>("surface_z", 0.0).first;
    this->cd = _sdf->Get<double>("drag_coefficient", 0.47).first;
    this->linearDrag = _sdf->Get<double>("linear_drag", 0.0).first;
    this->angularDrag = _sdf->Get<double>("angular_drag", 2e-5).first;
    this->volume = 4.0 / 3.0 * GZ_PI * std::pow(this->radius, 3);
    this->area = GZ_PI * this->radius * this->radius;
    auto world = gz::sim::World(gz::sim::worldEntity(_ecm));
    auto gravity = world.Gravity(_ecm);
    if (gravity) this->gravity = std::abs(gravity->Z());
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused) return;
    if (this->link == gz::sim::kNullEntity)
    {
      this->link = this->model.LinkByName(_ecm, this->linkName);
      if (this->link == gz::sim::kNullEntity) return;
      gz::sim::Link(this->link).EnableVelocityChecks(_ecm, true);
      return;  // velocity components become available on the next step
    }
    gz::sim::Link link(this->link);
    auto pose = link.WorldPose(_ecm);
    auto velocity = link.WorldLinearVelocity(_ecm);
    auto angular = link.WorldAngularVelocity(_ecm);
    if (!pose || !velocity || !angular) return;
    // Submerged cap height of a sphere centred at z (surface at surfaceZ).
    const double h = std::clamp(this->surfaceZ - pose->Pos().Z() + this->radius, 0.0, 2.0 * this->radius);
    const double submerged = GZ_PI * h * h * (3.0 * this->radius - h) / 3.0;
    const double fraction = submerged / this->volume;
    gz::math::Vector3d force(0, 0, this->density * this->gravity * submerged);
    const double speed = velocity->Length();
    force -= (*velocity) * (this->linearDrag * fraction +
                            0.5 * this->density * this->cd * this->area * fraction * speed);
    const gz::math::Vector3d torque = -(*angular) * (this->angularDrag * fraction);
    link.AddWorldWrench(_ecm, force, torque);
  }

private:
  gz::sim::Model model{gz::sim::kNullEntity};
  gz::sim::Entity link{gz::sim::kNullEntity};
  std::string linkName{"link"};
  double radius{0.02}, density{1000.0}, surfaceZ{0.0}, cd{0.47};
  double linearDrag{0.0}, angularDrag{2e-5}, volume{0.0}, area{0.0}, gravity{9.81};
};
}  // namespace sauvc

GZ_ADD_PLUGIN(sauvc::HydrodynamicBody, gz::sim::System,
              sauvc::HydrodynamicBody::ISystemConfigure,
              sauvc::HydrodynamicBody::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(sauvc::HydrodynamicBody, "sauvc::HydrodynamicBody")
