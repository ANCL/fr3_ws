function fic1_export_reference(hmfcRoot, outputDir)
% Reintegrate the authoritative MATLAB FIC1 without changing hmfc artifacts.
addpath(fullfile(hmfcRoot,'src'));
c = hmfc_parameters('fr3_20deg');
r = fic_simulation(struct('scenario','fr3_20deg','controllerIds',1, ...
    'makePlots',false,'saveResults',false));
run = r.runs(1);
assert(run.kf==0 && r.allChecksPassed);
if ~exist(outputDir,'dir'), mkdir(outputDir); end
n = numel(run.t);
data = zeros(n,19);
checks = zeros(numel(1:100:n),21); j=0;
for k=1:n
    p = c.p0+c.T*run.state(k,1); v=c.T*run.state(k,2);
    m=hmfc_robot_state(p,v,c,-1);
    [pd,dpd,ddpd]=hmfc_cartesian_reference(run.t(k),c.p0,c.T,c.targetX,c.duration,2,c.referenceStartX);
    up=ddpd+c.kv*(dpd-v)+c.kp*(pd-p);
    F=m.eta+m.Lambda*up-c.n*c.fd;
    q=[c.fr3QOffset(1)-m.q(1);m.q(2)-c.fr3QOffset(2)];
    dq=[-m.dq(1);m.dq(2)]; tau=[-run.tau(k,1);run.tau(k,2)];
    data(k,:)=[run.t(k),p',v',pd',dpd',q',dq',tau',up',F'];
    if mod(k-1,100)==0
        j=j+1; S=diag([-1,1]); J=m.J*S; M=S*m.M*S;
        checks(j,:)=[run.t(k),q',dq',J(:)',M(:)',(S*m.G)',(S*m.C*m.dq)',(m.dJdq)',tau'];
    end
end
names={'time_s','px_m','pz_m','vx_mps','vz_mps','pdx_m','pdz_m', ...
    'vdx_mps','vdz_mps','q2_rad','q4_rad','dq2_radps','dq4_radps', ...
    'tau2_Nm','tau4_Nm','upx_mps2','upz_mps2','Fx_N','Fz_N'};
writetable(array2table(data,'VariableNames',names),fullfile(outputDir,'fic1_ode.csv'));
writematrix(checks,fullfile(outputDir,'fic1_model_checks.csv'));
qPre=hmfc_inverse_kinematics(c.p0-[0;9.98e-6],c,-1);
config=struct('scenario','fr3_20deg','duration',c.duration,'kp',c.kp,'kv',c.kv, ...
    'fd',c.fd,'kf',0,'q2_initial',c.fr3QOffset(1)-qPre(1), ...
    'q4_initial',qPre(2)-c.fr3QOffset(2),'physics_step',1e-4,'control_rate',1000, ...
    'stiffness',1e6,'damping',1e3,'plane_z',0.2,'initial_preload',9.98);
fid=fopen(fullfile(outputDir,'fic1_parameters.json'),'w');
assert(fid>=0); cleanup=onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',jsonencode(config,PrettyPrint=true));
fprintf('Exported %d ODE samples and %d independent model checks.\n',n,j);
end
