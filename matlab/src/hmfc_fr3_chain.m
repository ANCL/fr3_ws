function [poses,source] = hmfc_fr3_chain(q)
%HMFC_FR3_CHAIN Official unloaded FR3 chain in base coordinates.
source=jsondecode(fileread(fullfile(hmfc_project_root(),'models','fr3_planar_source.json')));
poses=zeros(4,4,8);
H=eye(4);
for k=1:8
    joint=source.joints(k);
    a=joint.rpy;
    Rx=[1,0,0;0,cos(a(1)),-sin(a(1));0,sin(a(1)),cos(a(1))];
    Ry=[cos(a(2)),0,sin(a(2));0,1,0;-sin(a(2)),0,cos(a(2))];
    Rz=[cos(a(3)),-sin(a(3)),0;sin(a(3)),cos(a(3)),0;0,0,1];
    origin=[Rz*Ry*Rx,joint.xyz(:);0,0,0,1];
    angle=0;
    if k<=7, angle=q(k); end
    rotation=[cos(angle),-sin(angle),0,0;sin(angle),cos(angle),0,0;0,0,1,0;0,0,0,1];
    H=H*origin*rotation;
    poses(:,:,k)=H;
end
end
