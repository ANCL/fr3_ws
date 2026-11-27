#pragma once
#include <franka/robot_state.h>

namespace fr3_hmfc {
// Rigid tool with a flange-aligned EE and inertia expressed in flange axes.
struct SphereTool {
  double tcp_z=0, mass=0, com_z=0, ixx=0, izz=0, iyy=0;
  double com_x=0, com_y=0, ixy=0, ixz=0, iyz=0;
  void apply(franka::RobotState& state) const {
    state.F_T_EE={1,0,0,0,0,1,0,0,0,0,1,0,0,0,tcp_z,1};
    state.F_T_NE=state.F_T_EE;
    state.NE_T_EE=state.EE_T_K={1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1};
    state.m_ee=state.m_total=mass;
    state.F_x_Cee=state.F_x_Ctotal={com_x,com_y,com_z};
    state.I_ee=state.I_total={ixx,ixy,ixz,ixy,iyy>0 ? iyy : ixx,iyz,ixz,iyz,izz};
  }
};
}  // namespace fr3_hmfc
