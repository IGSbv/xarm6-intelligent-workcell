function report = validate_robot(cfg)
if nargin<1, cfg=setup_project(); end
r=load_project_robot(cfg,0);
fprintf('ROBOT VALIDATION\n'); showdetails(r);
names={}; limits=[]; axes=[];
for k=1:r.NumBodies
    b=r.Bodies{k};
    assert(b.Mass>=0 && all(isfinite([b.Mass b.CenterOfMass b.Inertia])),'Invalid inertial data.');
    if b.Mass>0
        I=b.Inertia;
        J=[I(1) I(6) I(5); I(6) I(2) I(4); I(5) I(4) I(3)];
        ev=eig(J);
        assert(min(ev)>0,'Nonpositive inertia in %s',b.Name);
        assert(max(ev)<=sum(ev)-max(ev)+1e-9,'Inertia triangle inequality failed in %s',b.Name);
    end
    if ~strcmp(b.Joint.Type,'fixed')
        assert(strcmp(b.Joint.Type,'revolute'),'Arm joint must be revolute.');
        assert(b.Mass>0,'Actuated child has no positive mass: %s',b.Name);
        names{end+1,1}=b.Joint.Name; %#ok<AGROW>
        limits(end+1,:)=b.Joint.PositionLimits; axes(end+1,:)=b.Joint.JointAxis; %#ok<AGROW>
    end
end
assert(numel(names)==6,'Exactly six active arm joints required.');
assert(all(cfg.q0>=limits(:,1) & cfg.q0<=limits(:,2)),'Initial position outside limits.');
jointTable=table(string(names),(1:6)',limits(:,1),limits(:,2),axes(:,1),axes(:,2),axes(:,3),...
    'VariableNames',{'Joint','CoordinateIndex','Lower_rad','Upper_rad','AxisX','AxisY','AxisZ'});
writetable(jointTable,fullfile(cfg.root,'results','data','joint_coordinates.csv'));
rng(cfg.seed,'twister'); minEigen=inf; symmetry=0; consistency=0; gravityError=0; affineError=0;
unit=load_project_robot(cfg,1);
for k=1:12
    q=cfg.q0+0.35*(rand(6,1)-0.5);
    q=max(limits(:,1)+0.01,min(limits(:,2)-0.01,q));
    dq=0.3*randn(6,1); ddq=0.5*randn(6,1);
    M=massMatrix(r,q); symmetry=max(symmetry,norm(M-M','fro'));
    minEigen=min(minEigen,min(eig((M+M')/2)));
    assert(min(eig(M))>0,'Mass matrix not SPD.');
    tau=inverseDynamics(r,q,dq,ddq);
    consistency=max(consistency,norm(forwardDynamics(r,q,dq,tau)-ddq,inf));
    assert(norm(inverseDynamics(r,q,zeros(6,1),zeros(6,1))-gravityTorque(r,q),inf)<1e-10);
    assert(norm(inverseDynamics(r,q,dq,zeros(6,1))-gravityTorque(r,q)-velocityProduct(r,q,dq),inf)<1e-10);
    T=getTransform(r,q,cfg.endEffector);
    assert(norm(T(1:3,1:3)'*T(1:3,1:3)-eye(3),'fro')<1e-10 && abs(det(T(1:3,1:3))-1)<1e-10);
    h=1e-6; numericG=zeros(6,1);
    for j=1:6
        e=zeros(6,1); e(j)=h;
        numericG(j)=(potential(r,q+e)-potential(r,q-e))/(2*h);
    end
    gravityError=max(gravityError,norm(numericG-gravityTorque(r,q),inf));
    if k<=3
        m=[0.4 2 5]; actual=load_project_robot(cfg,m(k));
        pred=tau+m(k)*(inverseDynamics(unit,q,dq,ddq)-tau);
        affineError=max(affineError,norm(inverseDynamics(actual,q,dq,ddq)-pred,inf));
    end
end
assert(symmetry<1e-10 && consistency<1e-8 && gravityError<1e-6 && affineError<1e-9,'Dynamics consistency failed.');
report=struct('jointTable',jointTable,'minimumMassMatrixEigenvalue',minEigen,...
    'massMatrixSymmetryError',symmetry,'inverseForwardError',consistency,...
    'potentialGradientGravityError',gravityError,'payloadAffineTorqueError',affineError,...
    'homeTransform',getTransform(r,cfg.q0,cfg.endEffector),'MATLAB',version,'seed',cfg.seed);
save(fullfile(cfg.root,'results','data','robot_validation.mat'),'report');
fid=fopen(fullfile(cfg.root,'results','data','robot_validation.json'),'w');
fprintf(fid,'%s',jsonencode(rmfield(report,'jointTable'),'PrettyPrint',true)); fclose(fid);
disp(rmfield(report,'jointTable')); fprintf('ROBOT_VALIDATION_PASSED\n');
end
function U=potential(r,q)
U=0;
for k=1:r.NumBodies
    b=r.Bodies{k}; T=getTransform(r,q,b.Name); p=T*[b.CenterOfMass(:);1];
    U=U-b.Mass*r.Gravity*p(1:3);
end
end
