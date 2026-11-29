#pragma once
#include <gz/sim/components/Component.hh>
#include <gz/sim/components/Factory.hh>

namespace fr3_hmfc {
using AnalyticNormalForce = gz::sim::components::Component<double, class AnalyticNormalForceTag>;
using AnalyticTangentialForce = gz::sim::components::Component<double, class AnalyticTangentialForceTag>;
GZ_SIM_REGISTER_COMPONENT("fr3_hmfc.AnalyticNormalForce", AnalyticNormalForce)
GZ_SIM_REGISTER_COMPONENT("fr3_hmfc.AnalyticTangentialForce", AnalyticTangentialForce)
}  // namespace fr3_hmfc
