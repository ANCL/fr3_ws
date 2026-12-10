function c = hmfc_parameters(scenario,tool)
%HMFC_PARAMETERS Common SI parameters for numerical and Simscape simulations.
%   Robot, contact scene, FIC gains, initial state and sampling defaults are
%   defined here, along with the matched normal-estimation settings.
if nargin==0, scenario='standard'; end
if nargin<2, tool=[]; end
scenario=validatestring(scenario,{'standard','wam_move','wam_large_angle','wam_handoff','wam_theorem','fr3_theorem','fr3_20deg'});
wamMove=~strcmp(scenario,'standard');
c.l1 = 0.6; c.l2 = 0.5;
if wamMove
    % Effective shoulder-to-elbow and elbow-to-tool vectors from zeus/wam7w.
    c.l1 = hypot(0.5500,0.045);
    c.l2 = hypot(0.3000+0.0609,0.045);
end
c.m1 = 2.0; c.m2 = 1.5;
c.lc1 = c.l1/2; c.lc2 = c.l2/2;
c.I1 = c.m1*c.l1^2/12; c.I2 = c.m2*c.l2^2/12;
c.base = [0;0];
c.lc1y = 0; c.lc2y = 0;
c.g = 9.81;
c.kp = 25; c.kv = 10; c.fd = 10;
c.initialAngleDeg = 5; c.sectorHalfWidthDeg = 6;
c.gamma = 0.4; c.Tc = [1;0];
c.surfaceAngle = 0;
c.n = [-sin(c.surfaceAngle); cos(c.surfaceAngle)];
c.T = [0,1;-1,0]*c.n;
c.p0 = [0.6;0.4];
c.initialVelocity = 0;
c.q2Min = 70*pi/180; c.q2Max = 115*pi/180;
c.xMin = -0.04; c.xMax = 0.16;
c.initialX = 0;
c.referenceStartX = 0;
c.targetX = 0.08;
c.duration = 6; c.outputStep = 0.002;
if wamMove
    % Project the configured WAM joints 2 and 4 onto the base x/z plane.
    shoulder = 1.164+atan2(0.045,0.5500);
    forearm = 1.164+2.026-atan2(0.045,0.3000+0.0609);
    c.p0 = c.l1*[sin(shoulder);cos(shoulder)]+c.l2*[sin(forearm);cos(forearm)];
    c.targetX = 0.30;
    c.duration = 36;
    c.initialAngleDeg = 3; c.sectorHalfWidthDeg = 4;
    c.q2Min = -115*pi/180;
    c.q2Max = -30*pi/180;
    c.xMax = 0.32;
end
if strcmp(scenario,'wam_large_angle')
    c.initialX = 0.045;
    c.referenceStartX = 0.050;
    c.targetX = 0.235;
    c.kp = 169; c.kv = 26;
    c.gamma = 0.20;
    c.xMax = 0.266;
    c.initialAngleDeg = 43;
    c.sectorHalfWidthDeg = 43;
elseif strcmp(scenario,'wam_handoff')
    c.initialX = 0.04;
    c.referenceStartX = 0.14;
    c.kp = 81; c.kv = 32;
    c.gamma = 0.20;
    c.xMin = -0.01; c.xMax = 0.31;
    c.initialAngleDeg = -33;
    c.sectorHalfWidthDeg = 33.5;
elseif ismember(scenario,{'wam_theorem','fr3_theorem','fr3_20deg'})
    c.referenceStartX = 0.10;
    c.kp = 50; c.kv = 22;
    c.gamma = 0.20;
    c.xMin = -0.01; c.xMax = 0.31;
    c.initialAngleDeg = -15;
    c.sectorHalfWidthDeg = 15.5;
end
if ismember(scenario,{'fr3_theorem','fr3_20deg'})
    c = hmfc_fr3_parameters(c,tool);
else
    assert(isempty(tool),'HMFC:Tool','The sphere tool uses an FR3 scenario.');
end
if strcmp(scenario,'fr3_20deg')
    c.initialAngleDeg = -20;
    c.sectorHalfWidthDeg = 20.5;
end
if ismember(scenario,{'wam_large_angle','wam_handoff','wam_theorem','fr3_theorem','fr3_20deg'})
    qLower = hmfc_inverse_kinematics(c.p0+c.T*c.xMin,c,-1);
    qUpper = hmfc_inverse_kinematics(c.p0+c.T*c.xMax,c,-1);
    c.q2Min = qLower(2);
    c.q2Max = qUpper(2);
end
c.minSinQ2 = min(abs(sin([c.q2Min,c.q2Max])));
c.q0 = hmfc_inverse_kinematics(c.p0+c.T*c.initialX,c,sign(c.q2Min));
assert(c.q0(2)>c.q2Min && c.q0(2)<c.q2Max,'HMFC:Region', ...
    'Initial elbow angle must be inside the operating region.');
J = hmfc_jacobian(c.q0,c);
c.dq0 = J\(c.T*c.initialVelocity);
c.setpoint = c.p0+c.T*c.targetX;
end
