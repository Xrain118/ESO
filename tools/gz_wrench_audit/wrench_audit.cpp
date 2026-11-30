// Read-only, physics-step evidence. ApplyLinkWrench runs at -10, this at -9,
// motor systems and Physics at 0. No commands or dynamics parameters are changed.
#include <array>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>

namespace pregme {
class WrenchAudit : public gz::sim::System,
                    public gz::sim::ISystemConfigure,
                    public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override {
    file.open(sdf->Get<std::string>("output"));
    if (!file) throw std::runtime_error("Cannot open wrench audit output");
    file << std::setprecision(17)
         << "state_us,step_end_us,fx,fy,fz,tx,ty,tz,qw,qx,qy,qz,wx,wy,wz,r0,r1,r2,r3\n";
  }
  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    using namespace gz::sim;
    if (info.paused) return;
    if (base == kNullEntity) {
      const auto entity = ecm.EntityByComponents(components::Model(), components::Name("x500_0"));
      if (entity == kNullEntity) return;
      Model model(entity);
      base = model.LinkByName(ecm, "base_link");
      if (base == kNullEntity) return;
      for (size_t i = 0; i < joints.size(); ++i)
        joints[i] = model.JointByName(ecm, "rotor_" + std::to_string(i) + "_joint");
      Link(base).EnableVelocityChecks(ecm);
      return;
    }
    const auto rate = Link(base).WorldAngularVelocity(ecm);
    if (!rate) return;
    std::array<double, 4> speed;
    for (size_t i = 0; i < joints.size(); ++i) {
      const auto velocity = ecm.Component<components::JointVelocity>(joints[i]);
      if (!velocity || velocity->Data().empty()) return;
      speed[i] = velocity->Data()[0];
    }
    const auto q = worldPose(base, ecm).Rot();
    const auto omega = q.RotateVectorReverse(*rate);
    const auto wrench = ecm.Component<components::ExternalWorldWrenchCmd>(base);
    gz::msgs::Wrench zero;
    const auto &w = wrench ? wrench->Data() : zero;
    const auto end = std::chrono::duration_cast<std::chrono::microseconds>(info.simTime).count();
    const auto dt = std::chrono::duration_cast<std::chrono::microseconds>(info.dt).count();
    file << end - dt << ',' << end << ','
         << w.force().x() << ',' << w.force().y() << ',' << w.force().z() << ','
         << w.torque().x() << ',' << w.torque().y() << ',' << w.torque().z() << ','
         << q.W() << ',' << q.X() << ',' << q.Y() << ',' << q.Z() << ','
         << omega.X() << ',' << omega.Y() << ',' << omega.Z();
    for (auto value : speed) file << ',' << value;
    file << '\n';
    // Persist even when the simulator is terminated after disarm.
    if (end % 100000 == 0) file.flush();
  }
 private:
  std::ofstream file;
  gz::sim::Entity base{gz::sim::kNullEntity};
  std::array<gz::sim::Entity, 4> joints{};
};
}
GZ_ADD_PLUGIN(pregme::WrenchAudit, gz::sim::System,
              pregme::WrenchAudit::ISystemConfigure, pregme::WrenchAudit::ISystemPreUpdate)
