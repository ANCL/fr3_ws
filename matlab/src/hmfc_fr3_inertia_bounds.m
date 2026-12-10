function [massMin,massMax] = hmfc_fr3_inertia_bounds(robot,domain)
%HMFC_FR3_INERTIA_BOUNDS Uniform COM-aware bounds over the entire elbow interval.
% In axes aligned with link 2, Lambda is quadratic in cot(q2). Each segment
% lies in the convex hull of its three quadratic Bernstein control matrices.
assert(-pi<domain.q2Min && domain.q2Min<domain.q2Max && domain.q2Max<0);
edges=linspace(cot(domain.q2Max),cot(domain.q2Min),17);
massMin=inf; massMax=0;
for k=1:numel(edges)-1
    t=[edges(k),(edges(k)+edges(k+1))/2,edges(k+1)];
    L=zeros(2,2,3);
    for j=1:3
        q2=atan2(-1,-t(j));
        model=hmfc_robot_model([-q2;q2],zeros(2,1),robot);
        L(:,:,j)=model.Lambda;
    end
    L(:,:,2)=2*L(:,:,2)-(L(:,:,1)+L(:,:,3))/2;
    for j=1:3
        spectrum=eig(L(:,:,j));
        massMin=min(massMin,min(spectrum));
        massMax=max(massMax,max(spectrum));
    end
end
massMin=massMin-1e-10; massMax=massMax+1e-10;
assert(massMin>0,'HMFC:FR3Inertia','FR3 inertia bound must be positive.');
end
