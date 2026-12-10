function model = hmfc_robot_state(position,velocity,robot,elbowSign)
%HMFC_ROBOT_STATE Reconstruct the robot model from Cartesian measurements.
%   Contact and certificate-region checks belong to each simulation.
if nargin<4, elbowSign=1; end
q = hmfc_inverse_kinematics(position,robot,elbowSign);
J = hmfc_jacobian(q,robot);
dq = J\velocity;
model = hmfc_robot_model(q,dq,robot);
end
