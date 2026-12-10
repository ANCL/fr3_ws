function c = hmfc_fr3_parameters(c,tool)
%HMFC_FR3_PARAMETERS Exact planar reduction with FR3 joints 2 and 4 active.
% Locked joints: 1=3=5=7=0, 6=pi/2. Optional coaxial payload at the flange.
if nargin<2, tool=[]; end
[poses,source]=hmfc_fr3_chain([0;0;0;0;0;pi/2;0]);
shoulder=poses([1,3],4,2);
elbow=poses([1,3],4,4);
tip=poses([1,3],4,8);
if ~isempty(tool)
    tip=tip+poses([1,3],3,8)*tool.tcp_z;
    toolCom=tip+poses([1,3],3,8)*(tool.com_z-tool.tcp_z);
end
v1=elbow-shoulder; v2=tip-elbow;
a=[atan2(v1(2),v1(1));atan2(v2(2),v2(1))];
c.base=shoulder;
c.l1=norm(v1); c.l2=norm(v2);
c.fr3QOffset=[a(1);a(2)-a(1)];
c.fr3FixedQ=source.fixedQ(:);
c.fr3Limits=zeros(7,2);
c.fr3VelocityLimits=zeros(7,1); c.fr3EffortLimits=zeros(7,1);
for k=1:7
    limits=source.joints(k).limits;
    c.fr3Limits(k,:)=limits(1:2);
    c.fr3VelocityLimits(k)=limits(3); c.fr3EffortLimits(k)=limits(4);
end
for j=1:2
    groups={2:3,4:7}; indices=groups{j};
    origin=shoulder;
    if j==2, origin=elbow; end
    mass=0; com=zeros(2,1);
    for k=indices
        body=source.links(k);
        p=poses(:,:,k)*[body.com(:);1];
        mass=mass+body.mass;
        com=com+body.mass*p([1,3]);
    end
    if j==2 && ~isempty(tool)
        mass=mass+tool.mass;
        com=com+tool.mass*toolCom;
    end
    com=com/mass;
    inertia=0;
    for k=indices
        body=source.links(k);
        p=poses(:,:,k)*[body.com(:);1];
        R=poses(1:3,1:3,k);
        I=R*body.inertia*R';
        inertia=inertia+I(2,2)+body.mass*sum((p([1,3])-com).^2);
    end
    if j==2 && ~isempty(tool)
        inertia=inertia+tool.ixx+tool.mass*sum((toolCom-com).^2);
    end
    local=[cos(a(j)),sin(a(j));-sin(a(j)),cos(a(j))]*(com-origin);
    c.(sprintf('m%d',j))=mass;
    c.(sprintf('lc%d',j))=local(1);
    c.(sprintf('lc%dy',j))=local(2);
    c.(sprintf('I%d',j))=inertia;
end
c.p0=[0.45;0.20];
if ~isempty(tool), c.p0(2)=c.p0(2)+tool.radius; end
% Retain the 100 mm initial error within the FR3 10 rad/s^2 joint limit.
c.kp=25;
end
