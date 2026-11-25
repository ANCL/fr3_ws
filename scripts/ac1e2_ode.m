function ac1e2_ode(outputRoot, gain)
%AC1E2_ODE Seven-axis rigid-contact reference for the paired Gazebo experiments.
% Add the adjacent hmfc/src and this scripts directory to the MATLAB path.
validateattributes(gain,{'numeric'},{'scalar','real','finite','positive'});
run = fullfile(outputRoot,'iac1e2_0deg','gazebo');
g = jsondecode(fileread(fullfile(run,'iac1e2_run_config.json')));
robot = importrobot(fullfile(run,'iac1e2_loaded_model.urdf'),'DataFormat','column');
robot.Gravity = [0 0 -9.81];
tcp = 'tool_ball';
zero = zeros(7,1);
origins = zeros(4,4,8);
bodyMass = zeros(1,8);
bodyCOM = zeros(3,8);
bodyInertia = zeros(3,3,8);
parent = robot.BaseName;
for bodyIndex = 1:8
    link = sprintf('link%d',bodyIndex);
    origins(:,:,bodyIndex) = getTransform(robot,zero,link,parent);
    parent = link;
    if bodyIndex == 8, break; end
    body = getBody(robot,link);
    assert(isequal(body.Joint.JointAxis,[0,0,1]));
    bodyMass(bodyIndex) = body.Mass;
    com = body.CenterOfMass(:);
    bodyCOM(:,bodyIndex) = com;
    m = body.Inertia;
    % The imported inertia is about the body origin. Move it to the COM.
    bodyInertia(:,:,bodyIndex) = [m(1),m(6),m(5);m(6),m(2),m(4);m(5),m(4),m(3)] ...
        -body.Mass*((com'*com)*eye(3)-com*com');
end
bodyMass(8) = g.tool.mass;
bodyCOM(3,8) = g.tool.com_z;
bodyInertia(:,:,8) = diag([g.tool.ixx,g.tool.ixx,g.tool.izz]);
c = hmfc_parameters('fr3_20deg',g.tool);
[~,plant,~,task] = hmfc_parameter_groups(c);
held = [1,3,5,6,7];
q0 = g.q_initial;
p0 = plant.p0+plant.T*c.initialX;
for iteration = 1:4
    [p,j] = task_kinematics(q0);
    q0([2,4]) = q0([2,4])+j(:,[2,4])\(p0-p);
end
assert(norm(task_kinematics(q0)-p0,inf)<1e-12);
check_model(q0,zero);
check_model(q0+[-0.02;0.03;0.01;-0.04;0.02;0;0.01],[0.1;-0.2;0.3;-0.1;0;0.2;0.1]);
kf = 1;
preload = g.initial_normal_force;
lambda = (c.kv-sqrt(c.kv^2-4*c.kp))/2;
sector = deg2rad(c.sectorHalfWidthDeg);
grid = (0:c.outputStep:c.duration)';
options = odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',0.01);
simulate('ac1e2',0);
simulate('ac1e2',-20);
simulate('iac1e2',0);
simulate('iac1e2',-20);
simulate('fic1',0);

    function simulate(mode,initialAngleDeg)
        initialState = [q0;zeros(7,1);deg2rad(initialAngleDeg)];
        if strcmp(mode,'ac1e2')
            t = grid;
            y = projected_ode(initialState);
        else
            [t,y] = ode45(@(time,state) evaluate(time,state,mode),grid,initialState,options);
            assert(isequal(t,grid),'ODE ended prematurely.');
        end
        signals = zeros(numel(t),37);
        residual = zeros(numel(t),3);
        for k = 1:numel(t)
            [~,signals(k,:),residual(k,:)] = evaluate(t(k),y(k,:)',mode);
        end
        names = {'px_m','pz_m','vx_mps','vz_mps','pdx_m','pdz_m','vdx_mps','vdz_mps', ...
            'upx','upz','force_N','force_unblended_N','force_x_command_N','force_z_command_N', ...
            'angle_rad','angle_rate_radps'};
        names = [names,compose('q%d',1:7),compose('dq%d',1:7),compose('total%d',1:7)];
        samples = array2table([t,signals],'VariableNames',[{'time_s'},names]);
        assert(all(isfinite(signals),'all') && max(abs(residual),[],'all')<1e-9);
        assert(all(samples.force_N>0 & abs(samples.angle_rad)<=sector+1e-8), ...
            'Invalid contact or projection: force floor %.9g N, peak angle %.9g deg.', ...
            min(samples.force_N),rad2deg(max(abs(samples.angle_rad))));
        assert(max(abs(samples.pz_m-p0(2)))<1e-8);
        assert(all(samples.px_m>0.25 & samples.px_m<0.95));
        assert(abs(samples.pdx_m(end)-samples.px_m(end))<1e-5 && abs(samples.vx_mps(end))<1e-5);
        assert(abs(samples.angle_rad(end))<1e-6 && abs(samples.force_N(end)-c.fd)<1e-5);
        out = fullfile(outputRoot,sprintf('%s_%ddeg',mode,abs(initialAngleDeg)),'ode');
        if ~isfolder(out), mkdir(out); end
        writetable(samples,fullfile(out,[mode,'_ode.csv']));
        config = struct('controller',mode,'initial_angle_deg',initialAngleDeg,'ac1e2_gain',gain, ...
            'kp',c.kp,'kv',c.kv,'kf',kf,'fd',c.fd,'gamma_i',c.gamma,'initial_normal_force',preload, ...
            'tool',g.tool,'startup_s',1,'duration',c.duration,'matlab_version',version,'axes',7);
        checks = struct('passed',true,'samples',numel(t),'force_min_N',min(samples.force_N), ...
            'force_max_N',max(samples.force_N),'residual_inf',max(abs(residual),[],1));
        file = fopen(fullfile(out,[mode,'_ode_validation.json']),'w');
        assert(file>=0);
        closeFile = onCleanup(@() fclose(file));
        fprintf(file,'%s\n',jsonencode(struct('config',config,'checks',checks),'PrettyPrint',true));
        fprintf('%s %g deg: %d samples, reaction %.6f to %.6f N.\n', ...
            mode,initialAngleDeg,numel(t),checks.force_min_N,checks.force_max_N);
    end

    function [p,j] = task_kinematics(q)
        h = getTransform(robot,q,tcp);
        p = h([1,3],4);
        spatial = geometricJacobian(robot,q,tcp);
        j = spatial([4,6],:);
    end

    function [dy,logRow,check] = evaluate(time,state,mode)
        q = state(1:7);
        dq = state(8:14);
        angle = state(15);
        if nargout > 1
            [p,J,bias,M,eta] = fr3_dynamics(q,dq);
        else
            [p,J,bias,M] = fr3_dynamics(q,dq);
        end
        v = J*dq;
        [pd,dpd,ddpd] = hmfc_cartesian_reference(time,task.origin,task.axis, ...
            task.targetX,c.duration,2,task.referenceStartX);
        s = min(max(time,0),1);
        blend = s^3*(10+s*(-15+6*s));
        up = blend*(ddpd+c.kv*(dpd-v)+c.kp*(pd-p));
        posture = eye(7);
        A = [J;posture(held,:)];
        ddqFree = A\[up-bias;g.posture_kp*(q0(held)-q(held))-g.posture_kv*dq(held)];
        mobility = M\J';
        n = [-sin(angle);cos(angle)];
        command0 = -(1-blend)*preload*plant.n-blend*(1+kf)*c.fd*n;
        forceMap = plant.n+blend*kf*n;
        force = -(bias(2)+J(2,:)*(ddqFree+mobility*command0))/(J(2,:)*mobility*forceMap);
        uf = c.fd+kf*(c.fd-force);
        fc = -(1-blend)*preload*plant.n-blend*uf*n;
        ddq = ddqFree+mobility*(fc+plant.n*force);
        rate = 0;
        if strcmp(mode,'iac1e2')
            % Exact momentum cancellation gives the effective-angle dynamics.
            rate = -c.gamma*force*sin(angle);
        elseif strcmp(mode,'ac1e2')
            r = dpd-v+lambda*(pd-p);
            rate = gain*(uf/c.fd)*[cos(angle),sin(angle)]*r;
        end
        dy = [dq;ddq;rate];
        if nargout<2, return; end
        if strcmp(mode,'ac1e2') && abs(angle)>=sector-1e-12 && angle*rate>0
            rate = 0;
        end
        tau = M*ddqFree+eta+J'*fc;
        logRow = [p',v',pd',dpd',up',force,uf,fc',angle,rate,q',dq',tau'];
        check = [J(2,:)*ddq+bias(2), ...
            norm(M*ddq+eta-tau-J'*plant.n*force,inf), ...
            norm(fc-(command0+blend*kf*n*force),inf)];
    end

    function [p,J,bias,M,eta] = fr3_dynamics(q,dq)
        % Assemble the mass matrix from COM Jacobians and propagate bias accelerations.
        R = eye(3);
        p = zeros(3,1);
        omega = p; alpha = p; acc = p;
        axes = zeros(3,7); joint = axes;
        M = zeros(7);
        eta = zeros(7,1);
        for i = 1:8
            offset = R*origins(1:3,4,i);
            p = p+offset;
            acc = acc+cross3(alpha,offset)+cross3(omega,cross3(omega,offset));
            R = R*origins(1:3,1:3,i);
            last = min(i,7);
            if i <= 7
                joint(:,i) = p;
                axes(:,i) = R(:,3);
                spin = axes(:,i)*dq(i);
                alpha = alpha+cross3(omega,spin);
                omega = omega+spin;
                co = cos(q(i)); si = sin(q(i));
                R = R*[co,-si,0;si,co,0;0,0,1];
            end
            offset = R*bodyCOM(:,i);
            jw = axes(:,1:last);
            jv = cross3(jw,p+offset-joint(:,1:last));
            I = R*bodyInertia(:,:,i)*R';
            M(1:last,1:last) = M(1:last,1:last)+bodyMass(i)*(jv'*jv)+jw'*I*jw;
            if nargout > 4
                comAcc = acc+cross3(alpha,offset)+cross3(omega,cross3(omega,offset));
                eta(1:last) = eta(1:last)+jv'*(bodyMass(i)*(comAcc+[0;0;9.81]))+ ...
                    jw'*(I*alpha+cross3(omega,I*omega));
            end
        end
        offset = R(:,3)*g.tool.tcp_z;
        p = p+offset;
        J = cross3(axes,p-joint);
        bias = acc+cross3(alpha,offset)+cross3(omega,cross3(omega,offset));
        p = p([1,3]); J = J([1,3],:); bias = bias([1,3]);
    end

    function check_model(q,dq)
        [p,J,bias,M,eta] = fr3_dynamics(q,dq);
        [expectedP,expectedJ] = task_kinematics(q);
        [~,jp] = task_kinematics(q+1e-5*dq);
        [~,jm] = task_kinematics(q-1e-5*dq);
        assert(norm(p-expectedP,inf)<1e-12 && norm(J-expectedJ,inf)<1e-12);
        assert(norm(bias-(jp-jm)*dq/(2e-5),inf)<1e-9);
        massError = norm(M-massMatrix(robot,q),inf);
        torqueError = norm(eta-gravityTorque(robot,q)-velocityProduct(robot,q,dq),inf);
        assert(massError<1e-9,'URDF mass matrix residual %.9g.',massError);
        assert(torqueError<1e-9,'URDF bias torque residual %.9g.',torqueError);
    end

    function y = projected_ode(state)
        % Integrate to the sector edge, hold there, and release when the rate points inward.
        y = nan(numel(grid),15);
        start = grid(1);
        edge = 0;
        while start < grid(end)
            sol = ode45(@projected_rhs,[start,grid(end)],state, ...
                odeset(options,'Events',@sector_event,'InitialStep',1e-4));
            finish = sol.x(end);
            assert(finish > start,'Projection event did not advance time.');
            mask = grid>=start & grid<=finish;
            y(mask,:) = deval(sol,grid(mask))';
            if finish >= grid(end), break; end
            start = finish;
            state = sol.y(:,end);
            if edge == 0
                edge = sign(state(15));
                state(15) = edge*sector;
            else
                edge = 0;
            end
        end
        assert(all(isfinite(y),'all'),'Projected ODE ended prematurely.');

        function dy = projected_rhs(time,state)
            dy = evaluate(time,state,'ac1e2');
            if edge ~= 0, dy(15) = 0; end
        end

        function [value,terminal,direction] = sector_event(time,state)
            if edge == 0
                value = [state(15)-sector;state(15)+sector];
                if time == start, value = [min(value(1),-eps);max(value(2),eps)]; end
                terminal = [1;1];
                direction = [1;-1];
            else
                dy = evaluate(time,state,'ac1e2');
                value = edge*dy(15);
                terminal = 1;
                direction = -1;
            end
        end
    end
end

function v = cross3(a,b)
v = a([2,3,1],:).*b([3,1,2],:)-a([3,1,2],:).*b([2,3,1],:);
end
