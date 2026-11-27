// Copyright 2026 AUV Team. Apache-2.0.
//
// sauvc::WorldMonitor (world system): publishes physical facts for the
// independent simulator evaluator ONLY — robot contacts with any other
// entity and world poses of tracked task objects (payload ball, golf balls).
// Autonomy nodes must never subscribe to its topic; scripts/check_autonomy.py
// enforces this. Contacts are aggregated between publications so that short
// touches are not missed.
//
//   <robot_model>auv</robot_model>
//   <tracked_model>payload_ball</tracked_model>   (repeatable)
//   <topic>/sauvc/world_state</topic>
//   <rate>20</rate>
//   <clock_topic>/sauvc/clock</clock_topic>   (optional rate-limited simulation clock)
//   <clock_rate>100</clock_rate>
//
// The rate-limited clock exists because gz-sim publishes /clock on every physics
// step (1 kHz in this world); bridged to ROS, every node using simulation time
// would then process 1000 clock callbacks per second. Sensor messages keep their
// exact Gazebo timestamps; only the ROS time base is quantised (10 ms at 100 Hz).

#include <chrono>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>

namespace sauvc
{
class WorldMonitor : public gz::sim::System,
                     public gz::sim::ISystemConfigure,
                     public gz::sim::ISystemPreUpdate,
                     public gz::sim::ISystemPostUpdate
{
public:
  void Configure(const gz::sim::Entity &,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &,
                 gz::sim::EventManager &) override
  {
    this->robotName = _sdf->Get<std::string>("robot_model", "auv").first;
    auto element = std::const_pointer_cast<sdf::Element>(_sdf);
    for (auto e = element->FindElement("tracked_model"); e; e = e->GetNextElement("tracked_model"))
      this->trackedNames.push_back(e->Get<std::string>());
    this->period = 1.0 / std::max(1.0, _sdf->Get<double>("rate", 20.0).first);
    this->pub = this->node.Advertise<gz::msgs::StringMsg>(
        _sdf->Get<std::string>("topic", "/sauvc/world_state").first);
    const auto clockTopic = _sdf->Get<std::string>("clock_topic", "").first;
    if (!clockTopic.empty())
    {
      this->clockPeriod = 1.0 / std::max(1.0, _sdf->Get<double>("clock_rate", 100.0).first);
      this->clockPub = this->node.Advertise<gz::msgs::Clock>(clockTopic);
      this->clockEnabled = true;
    }
  }

  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &_ecm) override
  {
    // Request contact data for every robot collision (once the robot exists).
    if (!this->robotCollisions.empty()) return;
    auto robot = this->FindModel(_ecm, this->robotName);
    if (robot == gz::sim::kNullEntity) return;
    this->robot = robot;
    for (auto link : gz::sim::Model(robot).Links(_ecm))
    {
      for (auto collision : gz::sim::Link(link).Collisions(_ecm))
      {
        if (!_ecm.Component<gz::sim::components::ContactSensorData>(collision))
          _ecm.CreateComponent(collision, gz::sim::components::ContactSensorData());
        this->robotCollisions.insert(collision);
      }
    }
    gzmsg << "WorldMonitor: monitoring " << this->robotCollisions.size() << " robot collisions\n";
  }

  void PostUpdate(const gz::sim::UpdateInfo &_info, const gz::sim::EntityComponentManager &_ecm) override
  {
    const double now = std::chrono::duration<double>(_info.simTime).count();
    if (this->clockEnabled && (now - this->lastClock >= this->clockPeriod - 1e-9 || now < this->lastClock))
    {
      this->lastClock = now;
      gz::msgs::Clock clock;
      const auto sec = std::chrono::duration_cast<std::chrono::seconds>(_info.simTime);
      clock.mutable_sim()->set_sec(sec.count());
      clock.mutable_sim()->set_nsec(static_cast<int>(
          std::chrono::duration_cast<std::chrono::nanoseconds>(_info.simTime - sec).count()));
      this->clockPub.Publish(clock);
    }
    if (_info.paused || this->robot == gz::sim::kNullEntity) return;
    for (auto collision : this->robotCollisions)
    {
      auto data = _ecm.Component<gz::sim::components::ContactSensorData>(collision);
      if (!data) continue;
      for (const auto &contact : data->Data().contact())
      {
        gz::sim::Entity a = contact.collision1().id(), b = contact.collision2().id();
        gz::sim::Entity other = this->robotCollisions.count(a) ? b : a;
        if (this->robotCollisions.count(other)) continue;  // self contact
        double depth = 0.0;
        for (int i = 0; i < contact.depth_size(); ++i) depth = std::max(depth, contact.depth(i));
        const std::string self = gz::sim::scopedName(collision, _ecm, "::", false);
        const std::string otherName = gz::sim::scopedName(other, _ecm, "::", false);
        auto top = gz::sim::topLevelModel(other, _ecm);
        auto nameComp = _ecm.Component<gz::sim::components::Name>(top);
        const std::string key = self + "|" + otherName;
        auto &entry = this->touches[key];
        entry.depth = std::max(entry.depth, depth);
        entry.model = nameComp ? nameComp->Data() : otherName;
      }
    }
    if (now - this->lastPublish < this->period) return;
    this->lastPublish = now;
    std::ostringstream json;
    json << std::fixed << std::setprecision(5) << "{\"t\":" << now << ",\"robot\":" << PoseJson(gz::sim::worldPose(this->robot, _ecm))
         << ",\"contacts\":[";
    bool first = true;
    for (const auto &item : this->touches)
    {
      const auto split = item.first.find('|');
      json << (first ? "" : ",") << "{\"self\":\"" << item.first.substr(0, split) << "\",\"other\":\""
           << item.first.substr(split + 1) << "\",\"model\":\"" << item.second.model << "\",\"depth\":" << item.second.depth << "}";
      first = false;
    }
    json << "],\"objects\":{";
    first = true;
    for (const auto &name : this->trackedNames)
    {
      auto modelEntity = this->FindModel(_ecm, name);
      if (modelEntity == gz::sim::kNullEntity) continue;
      auto link = gz::sim::Model(modelEntity).CanonicalLink(_ecm);
      json << (first ? "" : ",") << "\"" << name << "\":" << PoseJson(gz::sim::worldPose(link, _ecm));
      first = false;
    }
    json << "}}";
    this->touches.clear();
    gz::msgs::StringMsg msg;
    msg.set_data(json.str());
    this->pub.Publish(msg);
  }

private:
  struct Touch { double depth{0.0}; std::string model; };

  static std::string PoseJson(const gz::math::Pose3d &_pose)
  {
    std::ostringstream out;
    out << std::fixed << std::setprecision(5) << "[" << _pose.Pos().X() << "," << _pose.Pos().Y() << "," << _pose.Pos().Z() << ","
        << _pose.Rot().X() << "," << _pose.Rot().Y() << "," << _pose.Rot().Z() << "," << _pose.Rot().W() << "]";
    return out.str();
  }

  gz::sim::Entity FindModel(const gz::sim::EntityComponentManager &_ecm, const std::string &_name) const
  {
    return _ecm.EntityByComponents(gz::sim::components::Name(_name), gz::sim::components::Model(),
                                   gz::sim::components::ParentEntity(gz::sim::worldEntity(_ecm)));
  }

  std::string robotName{"auv"};
  std::vector<std::string> trackedNames;
  gz::sim::Entity robot{gz::sim::kNullEntity};
  std::set<gz::sim::Entity> robotCollisions;
  std::map<std::string, Touch> touches;
  double period{0.05}, lastPublish{-1e9};
  double clockPeriod{0.01}, lastClock{-1e9};
  bool clockEnabled{false};
  gz::transport::Node node;
  gz::transport::Node::Publisher pub, clockPub;
};
}  // namespace sauvc

GZ_ADD_PLUGIN(sauvc::WorldMonitor, gz::sim::System,
              sauvc::WorldMonitor::ISystemConfigure,
              sauvc::WorldMonitor::ISystemPreUpdate,
              sauvc::WorldMonitor::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(sauvc::WorldMonitor, "sauvc::WorldMonitor")
