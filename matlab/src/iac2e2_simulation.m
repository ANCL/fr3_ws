function metrics = iac2e2_simulation(outputDir)
%IAC2E2_SIMULATION Reproduce the intrinsic-reference FR3 manuscript results.
if nargin==0
    outputDir = fullfile(fileparts(hmfc_project_root()),'results','matlab','iac2e2','data');
end
common = hmfc_parameters('fr3_20deg');
[robot,plant,c] = hmfc_parameter_groups(common);
theta = deg2rad(4);
sector = deg2rad([-8,12]); % AC only
T = [cos(theta);sin(theta)];
n = [-T(2);T(1)];
c.p0 = plant.p0;
c.gamma = common.gamma;
xRange = [-0.015,0.095];
assert(T'*(c.p0-robot.base)+xRange(1)>0); % Radius increases along this interval.
qLow = hmfc_inverse_kinematics(c.p0+T*xRange(1),robot,-1);
qHigh = hmfc_inverse_kinematics(c.p0+T*xRange(2),robot,-1);
plant.q2Min = qLow(2);
plant.q2Max = qHigh(2);
[massMin,massMax] = hmfc_fr3_inertia_bounds(robot,plant);
chi = (massMax-massMin)/(2*sqrt(massMin*massMax));

xMean = 0.04;
omega = 1;
v0 = 0.03;
initialModel = hmfc_robot_state(c.p0,T*v0,robot,-1);
lambda = (c.kv-sqrt(c.kv^2-4*c.kp))/2;
nu = c.kv-lambda;
nominal = hmfc_robot_state(c.p0+T*xMean,zeros(2,1),robot,-1);
G = (c.fd+(T'*nominal.Lambda*n)*c.kp*xMean)/(T'*nominal.Lambda*T);
alpha = c.gamma*c.fd; % Calibrate the locking test at z0=0.
gammaAC = alpha*(nu-alpha)/G; % Match the slow angular mode at the constant setpoint.
assert(gammaAC>0 && alpha<nu/2);

cases = {
    'hold_iac_k0',  'iac', 0,    -8, 0
    'hold_iac_k2',  'iac', 0,    -8, 2
    'track_iac_k0', 'iac', 0.012,-8, 0
    'track_iac_k2', 'iac', 0.012,-8, 2
    'lock_fic',     'fic', 0.012, 0, 2
    'lock_iac',     'iac', 0.012, 0, 2
    'lock_ac',      'ac',  0.012, 0, 2
};
options = odeset('RelTol',1e-9,'AbsTol',[1e-11,1e-11,1e-12],'MaxStep',0.01);
grid = (0:0.002:16)';
traces = cell(size(cases,1),1);
rows = cell(size(traces));
for i = 1:size(cases,1)
    [name,law,amplitude,z0deg,kf] = cases{i,:};
    z0 = deg2rad(z0deg);
    theta0 = theta+z0;
    angle0 = theta0;
    c.Tc = [cos(theta0);sin(theta0)]; % Fixed initial tangent, also used for beta.
    eps0 = abs(z0);
    if strcmp(law,'ac'), eps0=diff(sector); end
    rhoMin = cos(eps0)-chi*sin(eps0);
    if strcmp(law,'iac')
        angle0 = angle0+c.gamma*c.Tc'*initialModel.Lambda*T*v0;
    end
    bdMax = c.kp*xMean+amplitude*hypot(c.kp-omega^2,c.kv*omega);
    A = massMax*bdMax*sin(eps0);
    forceFloor = ((1+kf)*rhoMin*c.fd-A)/(1+kf*rhoMin);
    alphaZ = c.gamma*forceFloor*cos(eps0);
    Cf = (c.fd*(chi+eps0/2)+massMax*bdMax)/(1+kf*rhoMin);
    assert(rhoMin>0 && forceFloor>0);
    [t,y] = ode45(@dynamics,grid,[0;v0;angle0],options);
    assert(isequal(t,grid),'The rigid-contact integration ended prematurely.');

    samples = zeros(numel(t),8);
    maxResidual = 0;
    for j = 1:numel(t)
        [~,samples(j,:),residual] = dynamics(t(j),y(j,:)');
        maxResidual = max(maxResidual,norm(residual,inf));
    end
    d = array2table([t,y,samples],'VariableNames',{'time_s','x_m','dx_mps', ...
        'internal_angle_rad','xd_m','dxd_mps','force_N','force_command_N','z_rad', ...
        'q_elbow_rad','force_denominator','free_normal_accel_mps2'});
    d.error_m = d.xd_m-d.x_m;
    d.velocity_error_mps = d.dxd_mps-d.dx_mps;
    z = d.z_rad;
    f = d.force_N;
    assert(abs(z(1)-z0)<1e-12 && maxResidual<1e-9);
    assert(all(d.x_m>xRange(1) & d.x_m<xRange(2)));
    assert(all(d.q_elbow_rad>plant.q2Min & d.q_elbow_rad<plant.q2Max));
    if strcmp(law,'ac')
        assert(all(theta+z>=sector(1)-1e-9 & theta+z<=sector(2)+1e-9));
    end
    assert(all(d.force_denominator>=1+kf*rhoMin-1e-9));
    assert(all(d.free_normal_accel_mps2<0) && min(f)>=forceFloor-1e-9);
    assert(all(abs(f-c.fd)<=Cf*abs(z)+1e-9));
    if strcmp(law,'iac')
        envelope = abs(z0)*exp(-alphaZ*t);
        assert(all(abs(z)<=envelope+1e-9));
        assert(all(diff(abs(z))<=1e-9) && all(z0*z>=-1e-9));
        assert(abs(d.error_m(end))<1e-7 && abs(d.velocity_error_mps(end))<1e-7);
        if amplitude==0
            assert(abs(d.internal_angle_rad(end)-theta)<1e-8);
        end
    end
    assert(abs(z(end))<deg2rad(0.01) && abs(f(end)-c.fd)<1e-5);
    lastOutside = find(abs(z)>=deg2rad(1),1,'last');
    if isempty(lastOutside), lastOutside=0; end
    rows{i} = {name,kf,z0deg,bdMax,forceFloor,min(f),max(abs(f-c.fd)),alphaZ, ...
        t(lastOutside+1),rad2deg(max(abs(z))),max(abs(d.error_m))*1000, ...
        abs(d.error_m(end))*1000,abs(d.velocity_error_mps(end))*1000,maxResidual};
    traces{i} = d;
end
metrics = cell2table(vertcat(rows{:}),'VariableNames',{'case_name','kf','z0_deg', ...
    'B_d_mps2','force_floor_N','min_force_N','peak_force_error_N','alpha_z_per_s', ...
    'angle_1deg_time_s','peak_angle_deg','peak_motion_error_mm','final_motion_error_mm', ...
    'final_velocity_error_mmps','max_equation_residual'});
metrics.alpha_z_per_s(~startsWith(metrics.case_name,{'hold_','track_','lock_iac'})) = NaN;
for i = [1,3]
    openLoop = traces{i};
    feedback = traces{i+1};
    expected = (openLoop.force_N(1)-c.fd)/feedback.force_denominator(1);
    assert(abs(feedback.force_N(1)-c.fd-expected)<1e-9);
end
fic = traces{5};
iac = traces{6};
ac = traces{7};
assert(max(abs(iac.z_rad))<1e-9 && max(abs(iac.force_N-c.fd))<1e-9);
assert(max(abs(iac.x_m-fic.x_m))<1e-9 && max(abs(iac.dx_mps-fic.dx_mps))<1e-9);
assert(max(abs(ac.z_rad))>deg2rad(1));
if ~isfolder(outputDir), mkdir(outputDir); end
for i = 1:numel(traces)
    writetable(traces{i},fullfile(outputDir,[cases{i,1},'.csv']));
end
writetable(metrics,fullfile(outputDir,'metrics.csv'));
fprintf('FR3: inertia bounds [%.9g, %.9g] kg, chi %.9g, rho_min %.9g, gamma_AC %.9g\n', ...
    massMin,massMax,chi,cosd(8)-chi*sind(8),gammaAC);
fprintf('Elbow range [%.9g, %.9g] deg, nominal motion rate %.9g /s\n', ...
    rad2deg(plant.q2Min),rad2deg(plant.q2Max),lambda);

    function [rate,sample,residual] = dynamics(time,state)
        p = c.p0+T*state(1);
        v = T*state(2);
        model = hmfc_robot_state(p,v,robot,-1);
        oscillation = amplitude*sin(omega*time);
        ref = struct('xtd',xMean+oscillation,'dxtd',amplitude*omega*cos(omega*time), ...
            'ddxtd',-omega^2*oscillation);
        if strcmp(law,'iac')
            cmd = hmfc_iac2e2_controller(p,v,ref,model,c,state(3),kf,0);
            angle = cmd.barTheta;
        else
            angle = state(3);
            S = [cos(angle);sin(angle)];
            nHat = [-S(2);S(1)];
            cartesian = struct('pd',c.p0+S*ref.xtd,'dpd',S*ref.dxtd,'ddpd',S*ref.ddxtd);
            cmd = hmfc_cartesian_controller(p,v,cartesian,model,c,nHat,kf,0);
        end
        [acceleration,force] = hmfc_rigid_contact(cmd,model,n);
        cmd.F = cmd.F0+cmd.forceFeedback*force;
        uf = c.fd+kf*(c.fd-force);
        angleRate = 0;
        if strcmp(law,'iac')
            angleRate = hmfc_iac1_update(cmd,force,v,model,c);
        elseif strcmp(law,'ac')
            rHat = ref.dxtd+lambda*ref.xtd-S'*(v+lambda*(p-c.p0));
            angleRate = gammaAC*(uf/c.fd)*rHat;
            if (angle<=sector(1) && angleRate<0) || (angle>=sector(2) && angleRate>0)
                angleRate = 0;
            end
        end
        rate = [state(2);T'*acceleration;angleRate];
        if nargout<2, return; end

        z = angle-theta;
        bd = ref.ddxtd+c.kv*ref.dxtd+c.kp*ref.xtd;
        lt = T'*model.Lambda*T;
        dn = n'*(model.Lambda\n);
        rho = cos(z)+(T'*model.Lambda*n)/lt*sin(z);
        a = bd*sin(z)/dn;
        D = 1+kf*rho;
        fTheory = ((1+kf)*rho*c.fd-a)/D;
        nominalAcceleration = bd-c.kv*state(2)-c.kp*state(1);
        freeAcceleration = n'*(model.Lambda\(cmd.F0-model.eta));
        sample = [ref.xtd,ref.dxtd,force,uf,z,model.q(2),D,freeAcceleration];
        residual = [n'*acceleration; force-fTheory; ...
            rate(2)-nominalAcceleration-(rho-1)*bd-uf*sin(z)/lt; ...
            freeAcceleration+dn*((1+kf)*rho*c.fd-a)];
        if strcmp(law,'iac')
            dz = angleRate-c.gamma*c.Tc'*(model.dLambda*v+model.Lambda*acceleration);
            residual(end+1) = dz+c.gamma*force*(sin(z-z0)+sin(z0));
        end
    end
end
