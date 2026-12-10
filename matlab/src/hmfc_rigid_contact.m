function [acceleration,force,ddq] = hmfc_rigid_contact(cmd,model,n)
%HMFC_RIGID_CONTACT Solve the joint dynamics and the normal acceleration constraint.
%   The reaction and instantaneous force feedback are solved together.
Jn = n'*model.J;
solution = [model.M,-model.J'*(n+cmd.forceFeedback);Jn,0]\ ...
    [model.J'*cmd.F0-model.C*model.dq-model.G;-n'*model.dJdq];
ddq = solution(1:2);
force = solution(3);
acceleration = model.J*ddq+model.dJdq;
end
