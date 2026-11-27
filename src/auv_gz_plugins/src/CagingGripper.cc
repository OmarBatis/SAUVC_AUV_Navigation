// Copyright 2026 AUV Team. Apache-2.0.
//
// sauvc::CagingGripper: grasp constraint for a caging claw or magnetic winch.
//
// The fingers and the extension stage are ordinary joints driven by
// gz::sim::systems::JointPositionController; the ball is an ordinary dynamic
// body. Contact physics decides whether closing fingers capture or push the
// ball. Because frictional grasps of a small wet sphere are numerically
// fragile, this system adds a fixed joint between the palm and the ball ONLY
// after valid physical engagement:
//   1. every finger joint is within <closed_tolerance> of <closed_position>
//      (the fingers have actually closed around the ball, not been blocked), and
//   2. the ball centre lies within <capture_radius> of the cage centre, and
//   3. both conditions have held continuously for <settle_time> seconds.
// Proximity of the robot alone can never engage the constraint. The joint is
// created at the CURRENT relative pose (nothing is teleported) and is removed
// as soon as any finger opens beyond <release_threshold>.
// With <magnet_topic>, the same joint instead models a powered magnetic face.
// Engagement needs a ball beneath the face within its lateral and gap limits.
// It engages as soon as it enters this range. The ball falls freely when power
// is removed. The rope ends at the moving tool.
//
// Fault injection (stress tests only): <fault_no_reengage>true</fault_no_reengage>
// disables engagement after the first release, emulating a cage that no longer
// secures the ball, so that the retry/failure paths of the mission can be exercised.
//
// Outputs:
//   <presence_topic>  gz.msgs.Boolean  emulated palm proximity switch: true when a
//                     ball centre is within <presence_radius> of the cage centre.
//                     This is the only grasp signal autonomy may use (plus joint
//                     states and cameras), matching a real switch/IR sensor.
//   <state_topic>     gz.msgs.StringMsg JSON with internal constraint state. For
//                     the simulator evaluator only; never for autonomy decisions.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Color.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/marker.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>

namespace sauvc
{
class CagingGripper : public gz::sim::System,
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
      gzerr << "CagingGripper must be attached to a model.\n";
      return;
    }
    this->palmName = _sdf->Get<std::string>("palm_link", "claw_palm").first;
    this->cageCenter = _sdf->Get<gz::math::Vector3d>("cage_center", gz::math::Vector3d(0, 0, -0.03)).first;
    this->closedPosition = _sdf->Get<double>("closed_position", 0.0).first;
    this->closedTolerance = _sdf->Get<double>("closed_tolerance", 0.06).first;
    this->releaseThreshold = _sdf->Get<double>("release_threshold", 0.20).first;
    this->captureRadius = _sdf->Get<double>("capture_radius", 0.014).first;
    this->presenceRadius = _sdf->Get<double>("presence_radius", 0.030).first;
    this->settleTime = _sdf->Get<double>("settle_time", 0.15).first;
    this->faultNoReengage = _sdf->Get<bool>("fault_no_reengage", false).first;
    const auto magnetTopic = _sdf->Get<std::string>("magnet_topic", "").first;
    this->magnetic = !magnetTopic.empty();
    if (this->magnetic)
      this->node.Subscribe(magnetTopic, &CagingGripper::OnMagnet, this);
    this->magnetFaceZ = _sdf->Get<double>("magnet_face_z", -0.034).first;
    this->ballRadius = _sdf->Get<double>("ball_radius", 0.020).first;
    this->magnetLateral = _sdf->Get<double>("magnet_lateral_range", 0.024).first;
    this->magnetGap = _sdf->Get<double>("magnet_gap_range", 0.022).first;
    this->winchExit = _sdf->Get<gz::math::Vector3d>(
        "winch_exit", gz::math::Vector3d(-0.12, 0, -0.15)).first;
    this->renderRope = _sdf->Get<bool>("render_winch_rope", false).first;
    if (this->faultNoReengage)
      gzwarn << "CagingGripper: FAULT INJECTION active - no engagement after the first release\n";
    const double rate = _sdf->Get<double>("publish_rate", 20.0).first;
    this->publishPeriod = 1.0 / std::max(1.0, rate);
    auto element = std::const_pointer_cast<sdf::Element>(_sdf);
    for (auto e = element->FindElement("finger_joint"); e; e = e->GetNextElement("finger_joint"))
      this->fingerNames.push_back(e->Get<std::string>());
    for (auto e = element->FindElement("object"); e; e = e->GetNextElement("object"))
      this->objectNames.push_back(e->Get<std::string>());
    const std::string modelName = this->model.Name(_ecm);
    const std::string presenceTopic = _sdf->Get<std::string>("presence_topic", "/model/" + modelName + "/claw/presence").first;
    const std::string stateTopic = _sdf->Get<std::string>("state_topic", "/model/" + modelName + "/claw/sim_state").first;
    this->presencePub = this->node.Advertise<gz::msgs::Boolean>(presenceTopic);
    this->statePub = this->node.Advertise<gz::msgs::StringMsg>(stateTopic);
    // A magnetic winch head (XYZ Octagon electromagnet) has no fingers: release and capture
    // depend on the magnet command only. A caging claw needs its finger joints.
    if ((!this->magnetic && this->fingerNames.empty()) || this->objectNames.empty())
      gzerr << "CagingGripper needs <object> elements and, without <magnet_topic>, <finger_joint> elements.\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused) return;
    const double now = std::chrono::duration<double>(_info.simTime).count();
    if (!this->Resolve(_ecm)) return;
    // Finger feedback (physics fills JointPosition once the component exists).
    std::vector<double> positions;
    bool closed = true, opened = false;
    for (auto joint : this->fingers)
    {
      auto q = _ecm.Component<gz::sim::components::JointPosition>(joint);
      if (!q || q->Data().empty()) return;
      const double value = q->Data()[0];
      positions.push_back(value);
      const double error = std::abs(value - this->closedPosition);
      closed = closed && error <= this->closedTolerance;
      opened = opened || error > this->releaseThreshold;
    }
    const gz::math::Pose3d palmPose = gz::sim::worldPose(this->palm, _ecm);
    const gz::math::Vector3d heldCenter = this->magnetic ?
        gz::math::Vector3d(0, 0, this->magnetFaceZ - this->ballRadius) : this->cageCenter;
    const gz::math::Vector3d holder = palmPose.Pos() + palmPose.Rot().RotateVector(heldCenter);
    double bestDistance = 1e9;
    std::size_t bestIndex = 0;
    for (std::size_t i = 0; i < this->objects.size(); ++i)
    {
      if (this->objects[i] == gz::sim::kNullEntity) continue;
      const double d = (gz::sim::worldPose(this->objects[i], _ecm).Pos() - holder).Length();
      if (d < bestDistance) { bestDistance = d; bestIndex = i; }
    }
    const bool magnetOn = this->magnetic && this->magnetEnabled.load();
    bool withinMagnetRange = false;
    if (this->magnetic && bestDistance < 1e8)
    {
      const auto ball = gz::sim::worldPose(this->objects[bestIndex], _ecm).Pos();
      const auto local = palmPose.Rot().Inverse().RotateVector(ball - palmPose.Pos());
      const double gap = this->magnetFaceZ - (local.Z() + this->ballRadius);
      withinMagnetRange = std::hypot(local.X(), local.Y()) <= this->magnetLateral &&
                          gap >= -0.003 && gap <= this->magnetGap;
    }
    std::string event;
    if (this->joint != gz::sim::kNullEntity)
    {
      if (this->magnetic ? !magnetOn : opened)
      {
        _ecm.RequestRemoveEntity(this->joint, true);
        this->joint = gz::sim::kNullEntity;
        event = "released " + this->attachedName;
        this->attachedName.clear();
        this->releasedOnce = true;
      }
    }
    else
    {
      const bool contact = this->magnetic ? magnetOn && withinMagnetRange :
                                          closed && bestDistance <= this->captureRadius;
      const bool engaged = contact && !(this->faultNoReengage && this->releasedOnce);
      if (engaged)
      {
        if (this->engagedSince < 0) this->engagedSince = now;
        if (this->magnetic || now - this->engagedSince >= this->settleTime)
        {
          this->joint = _ecm.CreateEntity();
          _ecm.CreateComponent(this->joint, gz::sim::components::DetachableJoint(
              {this->palm, this->objects[bestIndex], "fixed"}));
          this->attachedName = this->objectNames[bestIndex];
          event = "engaged " + this->attachedName;
          this->engagedSince = -1.0;
        }
      }
      else
      {
        this->engagedSince = -1.0;
      }
    }
    if (!event.empty())
    {
      gzmsg << "CagingGripper: " << event << " at t=" << now << "\n";
      this->events.push_back(event);
    }
    if (now - this->lastPublish >= this->publishPeriod || !event.empty())
    {
      this->lastPublish = now;
      // The magnetic holder's switch confirms actual retention. A ball
      // passing under the magnet during release is no longer held.
      const bool presence = this->magnetic ?
          this->joint != gz::sim::kNullEntity && bestDistance < 0.06 :
          bestDistance <= this->presenceRadius;
      const double cableLength = this->UpdateRope(_ecm, palmPose, now);
      gz::msgs::Boolean presenceMsg;
      presenceMsg.set_data(presence);
      this->presencePub.Publish(presenceMsg);
      std::ostringstream json;
      json << std::fixed << std::setprecision(4) << "{\"t\":" << now
           << ",\"attached\":\"" << this->attachedName << "\",\"presence\":" << (presence ? "true" : "false")
           << ",\"magnetic\":" << (this->magnetic ? "true" : "false")
           << ",\"magnet_on\":" << (magnetOn ? "true" : "false")
           << ",\"cable_payout_m\":" << cableLength
           << ",\"fingers_closed\":" << (closed ? "true" : "false") << ",\"nearest_object_distance\":"
           << (bestDistance < 1e8 ? bestDistance : -1.0) << ",\"finger_positions\":[";
      for (std::size_t i = 0; i < positions.size(); ++i) json << (i ? "," : "") << positions[i];
      json << "],\"events\":[";
      for (std::size_t i = 0; i < this->events.size(); ++i) json << (i ? "," : "") << "\"" << this->events[i] << "\"";
      json << "]}";
      this->events.clear();
      gz::msgs::StringMsg stateMsg;
      stateMsg.set_data(json.str());
      this->statePub.Publish(stateMsg);
    }
  }

private:
  void OnMagnet(const gz::msgs::Boolean &message)
  {
    this->magnetEnabled.store(message.data());
  }

  double UpdateRope(const gz::sim::EntityComponentManager &ecm,
                    const gz::math::Pose3d &palmPose, double now)
  {
    if (!this->magnetic || this->base == gz::sim::kNullEntity) return 0.;
    const auto basePose = gz::sim::worldPose(this->base, ecm);
    const auto exit = basePose.Pos() + basePose.Rot().RotateVector(this->winchExit);
    const auto tool = palmPose.Pos();
    const double length = (exit - tool).Length();
    if (!this->renderRope) return length;
    if (!this->ropeServiceReady && now >= this->nextRopeServiceCheck)
    {
      std::vector<gz::transport::ServicePublisher> providers;
      this->ropeServiceReady = this->node.ServiceInfo("/marker", providers);
      this->nextRopeServiceCheck = now + 1.;
    }
    if (!this->ropeServiceReady) return length;

    gz::msgs::Marker rope;
    rope.set_ns("sauvc_winch_rope");
    rope.set_id(1);
    if (length < 0.004)
    {
      if (this->ropeVisible)
      {
        rope.set_action(gz::msgs::Marker::DELETE_MARKER);
        this->node.Request("/marker", rope);
        this->ropeVisible = false;
      }
      return length;
    }
    rope.set_action(gz::msgs::Marker::ADD_MODIFY);
    rope.set_type(gz::msgs::Marker::CYLINDER);
    // The prismatic axis is the body Z axis. The visible cylinder represents
    // the taut paid-out cable. It does not add a second physics constraint.
    gz::msgs::Set(rope.mutable_pose(), gz::math::Pose3d((exit + tool) * .5, basePose.Rot()));
    rope.mutable_scale()->set_x(0.006);
    rope.mutable_scale()->set_y(0.006);
    rope.mutable_scale()->set_z(length);
    const gz::math::Color ropeColor(0.88f, 0.66f, 0.24f, 1.f);
    gz::msgs::Set(rope.mutable_material()->mutable_ambient(), ropeColor);
    gz::msgs::Set(rope.mutable_material()->mutable_diffuse(), ropeColor);
    this->ropeVisible = this->node.Request("/marker", rope);
    return length;
  }

  bool Resolve(gz::sim::EntityComponentManager &_ecm)
  {
    if (this->palm == gz::sim::kNullEntity)
      this->palm = this->model.LinkByName(_ecm, this->palmName);
    if (this->palm == gz::sim::kNullEntity) return false;
    if (this->magnetic && this->base == gz::sim::kNullEntity)
      this->base = this->model.LinkByName(_ecm, "base_link");
    if (this->fingers.size() != this->fingerNames.size())
    {
      this->fingers.clear();
      for (const auto &name : this->fingerNames)
      {
        auto joint = this->model.JointByName(_ecm, name);
        if (joint == gz::sim::kNullEntity) { this->fingers.clear(); return false; }
        if (!_ecm.Component<gz::sim::components::JointPosition>(joint))
          _ecm.CreateComponent(joint, gz::sim::components::JointPosition());
        this->fingers.push_back(joint);
      }
    }
    if (this->objects.size() != this->objectNames.size()) this->objects.assign(this->objectNames.size(), gz::sim::kNullEntity);
    const auto world = gz::sim::worldEntity(_ecm);
    bool any = false;
    for (std::size_t i = 0; i < this->objectNames.size(); ++i)
    {
      if (this->objects[i] == gz::sim::kNullEntity)
      {
        auto modelEntity = _ecm.EntityByComponents(gz::sim::components::Name(this->objectNames[i]),
                                                   gz::sim::components::Model(),
                                                   gz::sim::components::ParentEntity(world));
        if (modelEntity != gz::sim::kNullEntity)
          this->objects[i] = gz::sim::Model(modelEntity).CanonicalLink(_ecm);
      }
      any = any || this->objects[i] != gz::sim::kNullEntity;
    }
    return any;
  }

  gz::sim::Model model{gz::sim::kNullEntity};
  gz::sim::Entity palm{gz::sim::kNullEntity}, joint{gz::sim::kNullEntity}, base{gz::sim::kNullEntity};
  std::string palmName, attachedName;
  std::vector<std::string> fingerNames, objectNames, events;
  std::vector<gz::sim::Entity> fingers, objects;
  gz::math::Vector3d cageCenter{0, 0, -0.03};
  double closedPosition{0.0}, closedTolerance{0.06}, releaseThreshold{0.20};
  double captureRadius{0.014}, presenceRadius{0.030}, settleTime{0.15};
  bool faultNoReengage{false}, releasedOnce{false};
  bool magnetic{false}, renderRope{false}, ropeServiceReady{false}, ropeVisible{false};
  std::atomic<bool> magnetEnabled{true};
  gz::math::Vector3d winchExit{-0.12, 0., -0.15};
  double magnetFaceZ{-0.034}, ballRadius{0.020}, magnetLateral{0.024}, magnetGap{0.022};
  double nextRopeServiceCheck{0.0};
  double engagedSince{-1.0}, lastPublish{-1e9}, publishPeriod{0.05};
  gz::transport::Node node;
  gz::transport::Node::Publisher presencePub, statePub;
};
}  // namespace sauvc

GZ_ADD_PLUGIN(sauvc::CagingGripper, gz::sim::System,
              sauvc::CagingGripper::ISystemConfigure,
              sauvc::CagingGripper::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(sauvc::CagingGripper, "sauvc::CagingGripper")
