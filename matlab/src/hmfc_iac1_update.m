function dhatTheta = hmfc_iac1_update(cmd,force,velocity,model,controller)
%HMFC_IAC1_UPDATE Propagate the internal angle using scalar measured force.
gp = cmd.F-model.eta+model.dLambda*velocity;
dhatTheta = controller.gamma*controller.Tc'*(gp+cmd.nbar*force);
end
