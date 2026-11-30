#include "Telemetry.hh"
#include <array>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <gz/sim/Link.hh>
#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <stdexcept>
#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/double_v.pb.h>
#ifdef ROTOR_TEST
#include <gz/plugin/Register.hh>
#else
#include <gz/plugin/RegisterMore.hh>
#endif
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

namespace tarot_telemetry {
using namespace gz;
using namespace gz::sim;
using V = math::Vector3d;
struct Blade { V air, hub; math::Quaterniond rot; double alpha=0, omega=0, signedLift=0; V force{0,0,0}, moment{0,0,0}, axis{0,0,0}; bool seen=false; };
struct Frame {
  int64_t stamp=-1;
  double mass=0;
  V com{0,0,0};
  math::Quaterniond worldFromBody;
  bool valid=false;
  std::array<Blade,16> blades{};
};
struct State { Entity body=kNullEntity; Frame frame; };
static std::mutex guard;
static std::map<Entity,State> states;

static math::Pose3d Pose(Entity e, const EntityComponentManager &ecm) {
  auto p=ecm.Component<components::WorldPose>(e);
  return p ? p->Data() : worldPose(e,ecm);
}
static bool Descendant(Entity e, Entity model, const EntityComponentManager &ecm) {
  for (unsigned depth=0; depth<128 && e!=kNullEntity; ++depth) {
    if(e==model) return true;
    auto p=ecm.Component<components::ParentEntity>(e);
    if(!p) return false;
    e=p->Data();
  }
  return false;
}
static Frame NewFrame(Entity model, Entity body, int64_t stamp,
                      const EntityComponentManager &ecm) {
  Frame f; f.stamp=stamp;
  if(body==kNullEntity) return f;
  f.worldFromBody=Pose(body,ecm).Rot();
  // Include every descendant link, including moving gimbal/payload links.
  ecm.Each<components::Link,components::Inertial>(
    [&](const Entity &e,const components::Link*,const components::Inertial *in) {
      if(!Descendant(e,model,ecm)) return true;
      const double m=in->Data().MassMatrix().Mass();
      if(m>0) { f.mass+=m; f.com+=(Pose(e,ecm)*in->Data().Pose()).Pos()*m; }
      return true;
    });
  if(f.mass>0 && std::isfinite(f.mass)) {
    f.com/=f.mass; f.valid=f.com.IsFinite();
  }
  return f;
}
void Submit(Entity model, unsigned rotor, unsigned blade, int64_t stamp,
            Entity link, const V &force, const V &moment, const V &airVelocity, double alpha, double signedLift,
            const EntityComponentManager &ecm) {
  std::lock_guard<std::mutex> lock(guard);
  auto it=states.find(model);
  if(it==states.end() || rotor>=8 || blade>=2 || link==kNullEntity) return;
  auto &s=it->second;
  if(s.frame.stamp!=stamp) s.frame=NewFrame(model,s.body,stamp,ecm);
  auto &f=s.frame; auto &b=f.blades[rotor*2+blade];
  if(b.seen) { f.valid=false; return; } // duplicate plugin must not pass silently
  b.seen=true;
  const auto pose=Pose(link,ecm);
  // Captured moment already includes blade cp x force; do NOT add it again.
  b.force=force;
  b.moment=moment+(pose.Pos()-f.com).Cross(force);
  b.axis=pose.Rot().RotateVector(V::UnitZ); // positive thrust axis of Iris rotor
  if (!f.valid) return;
  b.air=airVelocity;
  b.alpha=alpha;
  b.signedLift=signedLift;
  b.hub=pose.Pos()-f.com;
  b.rot=pose.Rot();
  auto rotorRate=Link(link).WorldAngularVelocity(ecm);
  auto bodyRate=Link(s.body).WorldAngularVelocity(ecm);
  if(!rotorRate || !bodyRate) { f.valid=false; return; }
  b.omega=(*rotorRate-*bodyRate).Dot(b.axis);
  if(!force.IsFinite() || !moment.IsFinite() || !b.moment.IsFinite()) f.valid=false;
}
static V BodyFRD(const V &world, const math::Quaterniond &worldFromFLU) {
  const auto flu=worldFromFLU.RotateVectorReverse(world);
  return V(flu.X(),-flu.Y(),-flu.Z());
}
class Reporter : public System, public ISystemConfigure, public ISystemPreUpdate,
                 public ISystemPostUpdate {
  Entity model=kNullEntity;
  std::string bodyName;
  std::ofstream blades; int64_t lastBlade=-1;
  std::ofstream csv;
  double rate=20;
  int64_t last=-1;
  uint32_t sequence=0;
 public:
  ~Reporter() override { std::lock_guard<std::mutex> lock(guard); states.erase(model); }
  void Configure(const Entity &e,const std::shared_ptr<const sdf::Element> &sdf,
                 EntityComponentManager &,EventManager &) override {
    model=e;
    if (const char *path = std::getenv("RLS_GZ_CSV")) {
      const char *run = std::getenv("RLS_GZ_RUN");
      if (!run) throw std::runtime_error("Missing RLS_GZ_RUN");
      csv.exceptions(std::ios::badbit | std::ios::failbit);
      csv.open(path);
      csv << "# RLS_GZ_RUN=" << run << "\nsim_us,tau_x,tau_y,tau_z,alpha_x,alpha_y,alpha_z\n";
      csv << std::setprecision(16);
      const char *bladePath=std::getenv("TAROT_BLADE_CSV");
      if (!bladePath) throw std::runtime_error("Missing TAROT_BLADE_CSV");
      blades.exceptions(std::ios::badbit|std::ios::failbit);
      blades.open(bladePath);
      blades << "# RLS_GZ_RUN=" << run << "\nsim_us,rotor,blade,vx,vy,vz,hx,hy,hz,qw,qx,qy,qz,omega,alpha_rad,lift_N\n";
      blades << std::setprecision(14);
    }
    bodyName=sdf->Get<std::string>("body_link");
    rate=sdf->Get<double>("publish_rate");
    if(!std::isfinite(rate)||rate<0) throw std::runtime_error("invalid publish_rate");
    std::lock_guard<std::mutex> lock(guard);
    if(states.count(model)) throw std::runtime_error("duplicate rotor reporter");
    states.emplace(model,State{});
  }
  void PreUpdate(const UpdateInfo &,EntityComponentManager &ecm) override {
    std::lock_guard<std::mutex> lock(guard);
    auto &s=states.at(model);
    if(s.body!=kNullEntity) return;
    const auto matches=entitiesFromScopedName(bodyName,ecm,model);
    if(matches.size()==1 && ecm.Component<components::Link>(*matches.begin()))
      { s.body=*matches.begin(); Link(s.body).EnableVelocityChecks(ecm); if (csv.is_open()) Link(s.body).EnableAccelerationChecks(ecm); }
  }
  void PostUpdate(const UpdateInfo &info,const EntityComponentManager &ecm) override {
    if(info.paused) return;
    const auto stamp=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    Frame f;
    Entity body;
    { std::lock_guard<std::mutex> lock(guard);
      const auto &state=states.at(model);
      f=state.frame;
      body=state.body;
    }
    if(f.stamp!=stamp || !f.valid) return;
    for(const auto &b:f.blades) if(!b.seen) return; // never mix samples from different steps
    if(last>=0 && stamp<last) last=-1;
    if(last>=0 && rate>0 && (stamp-last)*1e-9<1.0/rate) return;
    last=stamp;
    V totalM{0,0,0};
    ++sequence;
    const bool saveBlades = lastBlade<0 || stamp<lastBlade || stamp-lastBlade>=10000000;
    const math::Quaterniond frdFromFlu(3.141592653589793,0,0);
    for (unsigned i=0;i<f.blades.size();++i) {
      const Blade &b=f.blades[i];
      totalM+=BodyFRD(b.moment,f.worldFromBody);
      if (saveBlades && blades.is_open()) {
        const V v=BodyFRD(b.air,f.worldFromBody), h=BodyFRD(b.hub,f.worldFromBody);
        const auto q=frdFromFlu*f.worldFromBody.Inverse()*b.rot;
        blades << stamp/1000 << ',' << i/2 << ',' << i%2
               << ',' << v.X() << ',' << v.Y() << ',' << v.Z()
               << ',' << h.X() << ',' << h.Y() << ',' << h.Z()
               << ',' << q.W() << ',' << q.X() << ',' << q.Y() << ',' << q.Z()
               << ',' << b.omega << ',' << b.alpha << ',' << b.signedLift << '\n';
      }
    }
    if (saveBlades) lastBlade=stamp;
    if (csv.is_open()) {

      const auto worldAlpha = Link(body).WorldAngularAcceleration(ecm);
      if (worldAlpha && worldAlpha->IsFinite()) {
        const V alpha = BodyFRD(*worldAlpha, Pose(body,ecm).Rot());
        csv << stamp/1000 << ',' << totalM.X() << ',' << totalM.Y() << ',' << totalM.Z()
            << ',' << alpha.X() << ',' << alpha.Y() << ',' << alpha.Z() << '\n';
        if (sequence % 500 == 0) { csv.flush(); blades.flush(); }
      }
    }

  }
};
}
#ifndef ROTOR_TEST
GZ_ADD_PLUGIN(tarot_telemetry::Reporter, gz::sim::System,
              tarot_telemetry::Reporter::ISystemConfigure,
              tarot_telemetry::Reporter::ISystemPreUpdate,
              tarot_telemetry::Reporter::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(tarot_telemetry::Reporter,"tarot_telemetry::Reporter")
#endif
