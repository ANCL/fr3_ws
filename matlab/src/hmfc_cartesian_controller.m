function cmd = hmfc_cartesian_controller(position,velocity,ref,model,controller,n,kf,force)
%HMFC_CARTESIAN_CONTROLLER Cartesian FIC1 law with the supplied normal.
ep = ref.pd-position;
ev = ref.dpd-velocity;
up = ref.ddpd+controller.kv*ev+controller.kp*ep;
cmd = hmfc_force_command(up,model,n,controller.fd,kf,force);
cmd.reference = ref.pd;
cmd.referenceVelocity = ref.dpd;
cmd.referenceAcceleration = ref.ddpd;
cmd.positionError = ep;
cmd.velocityError = ev;
end
