// Copyright 2026 AUV Team. Apache-2.0.
//
// sauvc::JointStateRate (model system): rate-limited joint state publisher.
// Replaces gz::sim::systems::JointStatePublisher, which in gz-sim 8 publishes
// on every physics step (1 kHz here) and has no rate parameter. Message type
// and content match JointStatePublisher (gz.msgs.Model with one Joint per
// joint, axis1 position / velocity / force), so ros_gz_bridge converts it to
// sensor_msgs/msg/JointState unchanged.
//
//   <topic>/model/auv/joint_state</topic>
//   <update_rate>50</update_rate>
//   <joint_name>claw_extend</joint_name>   (repeatable; default: all joints)

#include <chrono>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/model.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointForce.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

namespace sauvc
{
class JointStateRate : public gz::sim::System,
                       public gz::sim::ISystemConfigure,
                       public gz::sim::ISystemPreUpdate,
                       public gz::sim::ISystemPostUpdate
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
      gzerr << "JointStateRate must be attached to a model\n";
      return;
    }
    auto element = std::const_pointer_cast<sdf::Element>(_sdf);
    for (auto e = element->FindElement("joint_name"); e; e = e->GetNextElement("joint_name"))
      this->names.push_back(e->Get<std::string>());
    this->period = 1.0 / std::max(1.0, _sdf->Get<double>("update_rate", 50.0).first);
    std::string topic = _sdf->Get<std::string>("topic", "").first;
    if (topic.empty())
      topic = "/model/" + this->model.Name(_ecm) + "/joint_state";
    this->pub = this->node.Advertise<gz::msgs::Model>(topic);
    this->Resolve(_ecm);
    gzmsg << "JointStateRate: " << this->joints.size() << " joints on [" << topic << "] at "
          << 1.0 / this->period << " Hz\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &_ecm) override
  {
    if (this->joints.empty()) this->Resolve(_ecm);
    for (auto joint : this->joints)
    {
      if (!_ecm.Component<gz::sim::components::JointPosition>(joint))
        _ecm.CreateComponent(joint, gz::sim::components::JointPosition());
      if (!_ecm.Component<gz::sim::components::JointVelocity>(joint))
        _ecm.CreateComponent(joint, gz::sim::components::JointVelocity());
    }
  }

  void PostUpdate(const gz::sim::UpdateInfo &_info, const gz::sim::EntityComponentManager &_ecm) override
  {
    const double now = std::chrono::duration<double>(_info.simTime).count();
    if (now < this->last) this->last = -1e9;      // simulation reset
    if (_info.paused || now - this->last < this->period - 1e-9 || this->joints.empty()) return;
    this->last = now;
    gz::msgs::Model msg;
    const auto sec = std::chrono::duration_cast<std::chrono::seconds>(_info.simTime);
    msg.mutable_header()->mutable_stamp()->set_sec(sec.count());
    msg.mutable_header()->mutable_stamp()->set_nsec(static_cast<int>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(_info.simTime - sec).count()));
    msg.set_name(this->model.Name(_ecm));
    msg.set_id(this->model.Entity());
    for (auto joint : this->joints)
    {
      auto *out = msg.add_joint();
      auto name = _ecm.Component<gz::sim::components::Name>(joint);
      out->set_name(name ? name->Data() : "");
      out->set_id(joint);
      auto position = _ecm.Component<gz::sim::components::JointPosition>(joint);
      auto velocity = _ecm.Component<gz::sim::components::JointVelocity>(joint);
      auto force = _ecm.Component<gz::sim::components::JointForce>(joint);
      if (position && !position->Data().empty()) out->mutable_axis1()->set_position(position->Data()[0]);
      if (velocity && !velocity->Data().empty()) out->mutable_axis1()->set_velocity(velocity->Data()[0]);
      if (force && !force->Data().empty()) out->mutable_axis1()->set_force(force->Data()[0]);
    }
    this->pub.Publish(msg);
  }

private:
  void Resolve(const gz::sim::EntityComponentManager &_ecm)
  {
    this->joints.clear();
    if (this->names.empty())
    {
      this->joints = this->model.Joints(_ecm);
      return;
    }
    for (const auto &name : this->names)
    {
      auto joint = this->model.JointByName(_ecm, name);
      if (joint == gz::sim::kNullEntity)
        gzwarn << "JointStateRate: joint [" << name << "] not found\n";
      else
        this->joints.push_back(joint);
    }
  }

  gz::sim::Model model{gz::sim::kNullEntity};
  std::vector<std::string> names;
  std::vector<gz::sim::Entity> joints;
  double period{0.02}, last{-1e9};
  gz::transport::Node node;
  gz::transport::Node::Publisher pub;
};
}  // namespace sauvc

GZ_ADD_PLUGIN(sauvc::JointStateRate, gz::sim::System,
              sauvc::JointStateRate::ISystemConfigure,
              sauvc::JointStateRate::ISystemPreUpdate,
              sauvc::JointStateRate::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(sauvc::JointStateRate, "sauvc::JointStateRate")
