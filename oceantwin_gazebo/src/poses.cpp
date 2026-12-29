// Moves the vehicles of a Gazebo world to the poses that the OceanTwin simulator computes.
//
// The simulator runs a little ahead of Gazebo. The plugin interpolates between two messages, so every
// vehicle is exactly where it belongs at the time of the camera image. The physics of Gazebo is not used.
// Gazebo opens paused. The plugin starts the time when the first poses arrive. Later it waits for the simulator
// in every step, so on a slow computer the time runs slower, but the vehicles always fit to the waves.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/world_control.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

namespace oceantwin
{
using namespace gz;
using Seconds = std::chrono::duration<double>;

class Poses : public sim::System, public sim::ISystemConfigure, public sim::ISystemPreUpdate
{
  struct Sample
  {
    double time;
    std::map<std::string, math::Pose3d> pose;
  };

  struct Chaser
  {
    std::string name, target;
    double distance{10.0}, height{4.0}, angle{0.55}, yaw{0.0}, level{0.0};
    bool follows{false};
    sim::Entity camera{sim::kNullEntity};
  };

  public: void Configure(const sim::Entity &, const std::shared_ptr<const sdf::Element> &_sdf,
                         sim::EntityComponentManager &, sim::EventManager &) override
  {
    const auto topic = _sdf->Get<std::string>("topic", "/oceantwin/poses").first;
    this->node.Subscribe(topic, &Poses::OnPoses, this);
    this->world = _sdf->Get<std::string>("world", "oceantwin").first;
    const auto sdf = _sdf->Clone();
    for (auto e = sdf->FindElement("chase"); e; e = e->GetNextElement("chase"))
    {
      Chaser c;
      c.name = e->Get<std::string>("name");
      c.target = e->Get<std::string>("target");
      c.distance = e->Get<double>("distance");
      c.height = e->Get<double>("height");
      c.angle = GZ_DTOR(e->Get<double>("angle", 32.0).first);
      this->chasers.push_back(c);
    }
  }

  private: void OnPoses(const msgs::Pose_V &_msg)
  {
    Sample s{0.0, {}};
    for (const auto &p : _msg.pose())
    {
      std::string name = p.name();
      for (const auto &d : p.header().data())
        if (d.key() == "child_frame_id" && d.value_size())
          name = d.value(0);
      s.time = p.header().stamp().sec() + 1e-9 * p.header().stamp().nsec();
      s.pose[name.substr(0, name.find('/'))] = msgs::Convert(p);
    }
    if (s.pose.empty())
      return;
    std::lock_guard<std::mutex> lock(this->mutex);
    if (!this->samples.empty() && s.time < this->samples.back().time)
      this->samples.clear();  // the simulator started again
    this->samples.push_back(std::move(s));
    while (this->samples.size() > 100)
      this->samples.pop_front();
    this->alive = true;
    this->fresh.notify_all();
  }

  public: void PreUpdate(const sim::UpdateInfo &_info, sim::EntityComponentManager &_ecm) override
  {
    const double t = Seconds(_info.simTime).count();
    std::unique_lock<std::mutex> lock(this->mutex);
    // A simulator that is silent for one second is paused or has ended. Then Gazebo goes on alone.
    if (!_info.paused && this->alive)
      this->alive = this->fresh.wait_for(lock, std::chrono::seconds(1), [this, t] { return this->samples.back().time >= t - 1e-6; });
    if (this->samples.empty())
      return;
    if (!this->started)
    {
      this->started = true;
      msgs::WorldControl go;
      go.set_pause(false);
      if (_info.paused)
        this->node.Request("/world/" + this->world + "/control", go, &Poses::OnStart, this);
    }
    while (this->samples.size() > 2 && this->samples[1].time <= t)
      this->samples.pop_front();
    const Sample &a = this->samples.front();
    const Sample &b = this->samples.size() > 1 ? this->samples[1] : a;
    const double f = b.time > a.time ? math::clamp((t - a.time) / (b.time - a.time), 0.0, 1.0) : 0.0;
    for (const auto &[name, p] : a.pose)
    {
      auto &e = this->entity[name];
      if (e == sim::kNullEntity)
        e = _ecm.EntityByComponents(sim::components::Name(name), sim::components::Model());
      const auto q = b.pose.find(name);
      if (e == sim::kNullEntity || q == b.pose.end())
        continue;
      const math::Pose3d pose(p.Pos() + f * (q->second.Pos() - p.Pos()),
                              math::Quaterniond::Slerp(f, p.Rot(), q->second.Rot(), true));
      Move(e, pose, _ecm);
      for (auto &c : this->chasers)
        if (name == c.target)
          Chase(c, pose, Seconds(_info.dt).count(), _ecm);
    }
  }

  private: void OnStart(const msgs::Boolean &_answer, const bool _ok)
  {
    this->started = _ok && _answer.data();
  }

  private: static void Move(sim::Entity _e, const math::Pose3d &_pose, sim::EntityComponentManager &_ecm)
  {
    _ecm.SetComponentData<sim::components::Pose>(_e, _pose);
    _ecm.SetChanged(_e, sim::components::Pose::typeId, sim::ComponentState::PeriodicChange);
  }

  // A camera that stays behind and beside the vehicle and does not roll with it.
  private: static void Chase(Chaser &_c, const math::Pose3d &_target, double _dt, sim::EntityComponentManager &_ecm)
  {
    if (_c.camera == sim::kNullEntity)
      _c.camera = _ecm.EntityByComponents(sim::components::Name(_c.name), sim::components::Model());
    if (_c.camera == sim::kNullEntity)
      return;
    if (!_c.follows)
      _c.yaw = _target.Yaw(), _c.level = _target.Z(), _c.follows = true;
    math::Angle turn(_target.Yaw() - _c.yaw);
    turn.Normalize();
    const double f = 1.0 - std::exp(-_dt / 1.5);
    _c.yaw += f * turn.Radian();
    // At the surface the height follows slowly, so that one sees how the waves lift the vehicle. A dive is not lost from view.
    _c.level += (1.0 - std::exp(-_dt / (_target.Z() < -2.0 ? 1.5 : 10.0))) * (_target.Z() - _c.level);
    _c.level = std::clamp(_c.level, _target.Z() - 0.3 * _c.distance, _target.Z() + 0.3 * _c.distance);
    const double a = _c.yaw + GZ_PI - _c.angle;  // 0 is behind the vehicle, 90 deg on the port side
    const math::Vector3d at(_target.X(), _target.Y(), _c.level);
    const math::Vector3d eye = at + math::Vector3d(_c.distance * std::cos(a), _c.distance * std::sin(a), _c.height);
    const math::Vector3d d = at - eye;
    Move(_c.camera, math::Pose3d(eye, math::Quaterniond(0.0, std::atan2(-d.Z(), std::hypot(d.X(), d.Y())), std::atan2(d.Y(), d.X()))), _ecm);
  }

  private: std::vector<Chaser> chasers;

  private: transport::Node node;
  private: std::mutex mutex;
  private: std::condition_variable fresh;
  private: bool alive{false};  // the simulator sends poses
  private: std::string world;
  private: std::atomic<bool> started{false};
  private: std::deque<Sample> samples;
  private: std::map<std::string, sim::Entity> entity;
};
}

GZ_ADD_PLUGIN(oceantwin::Poses, gz::sim::System, oceantwin::Poses::ISystemConfigure, oceantwin::Poses::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(oceantwin::Poses, "oceantwin::Poses")
