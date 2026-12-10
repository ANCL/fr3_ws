function q = hmfc_inverse_kinematics(position,robot,elbowSign)
%HMFC_INVERSE_KINEMATICS Nonsingular 2R configuration, positive elbow by default.
%   Only physical workspace validity is checked here. Certificate-region
%   limits belong to the simulation that uses this model.
if nargin<3, elbowSign=1; end
position = position-robot.base;
cos2 = (position'*position-robot.l1^2-robot.l2^2)/(2*robot.l1*robot.l2);
assert(abs(cos2)<1,'HMFC:Workspace','Unreachable or singular endpoint position.');
q2 = elbowSign*acos(cos2);
q1 = atan2(position(2),position(1)) ...
    -atan2(robot.l2*sin(q2),robot.l1+robot.l2*cos(q2));
q = [q1;q2];
end
