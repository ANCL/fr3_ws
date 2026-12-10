function [cmd,dhatTheta] = hmfc_iac2e2_controller(position,velocity,ref,model,controller,hatTheta,kf,force)
%HMFC_IAC2E2_CONTROLLER Intrinsic-reference motion and measured-force feedback.
%   ref contains the scalars xtd, dxtd and ddxtd. controller.p0 is the fixed
%   initial contact position. For rigid contact, solve with cmd.F0 and
%   cmd.forceFeedback, then evaluate the update at the solved force.
%   kf=0 disables direct force feedback for a matched baseline.
validateattributes(kf,{'numeric'},{'real','scalar','finite','nonnegative'});
beta = -controller.gamma*controller.Tc'*model.Lambda*velocity;
barTheta = hatTheta+beta;
tbar = [cos(barTheta);sin(barTheta)];
nbar = [-tbar(2);tbar(1)];
cartesian = struct('pd',controller.p0+tbar*ref.xtd, ...
    'dpd',tbar*ref.dxtd,'ddpd',tbar*ref.ddxtd);
cmd = hmfc_cartesian_controller(position,velocity,cartesian,model,controller,nbar,kf,force);
cmd.beta = beta;
cmd.barTheta = barTheta;
cmd.nbar = nbar;
if nargout>1
    dhatTheta = hmfc_iac1_update(cmd,force,velocity,model,controller);
end
end
