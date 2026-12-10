function cmd = hmfc_force_command(up,model,n,fd,kf,force)
%HMFC_FORCE_COMMAND Map Cartesian acceleration and scalar force to joint torque.
%   F0 and forceFeedback give the affine force law used by the rigid ODE plant.
F0 = model.eta+model.Lambda*up-n*(1+kf)*fd;
F = F0+(n*kf)*force;
cmd = struct('up',up,'F0',F0,'forceCommand',fd+kf*(fd-force), ...
    'forceFeedback',n*kf,'F',F,'tau',model.J'*F);
end
