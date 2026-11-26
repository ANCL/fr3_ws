#pragma once
#include <franka/robot_state.h>

namespace fr3_hmfc {
// Flange-aligned rigid tool with diagonal inertia; values are extracted from its URDF.
struct SphereTool {
  double tcp_z=0, mass=0, com_z=0, ixx=0, izz=0, iyy=0;
  void apply(franka::RobotState& state) const {
    state.F_T_EE={1,0,0,0,0,1,0,0,0,0,1,0,0,0,tcp_z,1};
    state.F_T_NE=state.F_T_EE;
    state.NE_T_EE=state.EE_T_K={1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1};
    state.m_ee=state.m_total=mass;
    state.F_x_Cee=state.F_x_Ctotal={0,0,com_z};
    state.I_ee=state.I_total={ixx,0,0,0,iyy>0 ? iyy : ixx,0,0,0,izz};
  }
};
}  // namespace fr3_hmfc
