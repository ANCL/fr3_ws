#pragma once
#include <gz/sim/components/Component.hh>
#include <gz/sim/components/Factory.hh>

namespace fr3_hmfc {
using Fic1PhysicsTime = gz::sim::components::Component<double, class Fic1PhysicsTimeTag>;
GZ_SIM_REGISTER_COMPONENT("fr3_hmfc.Fic1PhysicsTime", Fic1PhysicsTime)
}  // namespace fr3_hmfc
