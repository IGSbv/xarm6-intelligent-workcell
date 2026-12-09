function sol = ext_ik(m,target,opts)
%EXT_IK Damped-least-squares inverse kinematics with limits, reachability and singularity checks.
%   target.p (3x1, m)            required, world frame, link6 flange (+ opts.tcpOffset)
%   target.R (3x3) or []         optional tool orientation (world frame); [] = position only
%   opts: q0 (6x1, current joints; solution selection is continuous w.r.t. this), lower, upper,
%         posTol (1e-4 m), oriTol (1e-3 rad), nSeeds (12), sigmaMin (0.02), tcpOffset, margin (0.0 rad)
% Returns sol.status in {ok, near_singular, unreachable, violates_joint_limits, no_convergence},
% sol.q (6x1 or []), sol.posErr, sol.oriErr, sol.sigmaMin, sol.candidates (6xK, ranked by distance
% to q0), sol.reachable. Deterministic (portable seeded generator).
q0=opts.q0(:); lo=opts.lower(:); hi=opts.upper(:);
posTol=getd(opts,'posTol',1e-4); oriTol=getd(opts,'oriTol',1e-3); nSeeds=getd(opts,'nSeeds',12);
sMin=getd(opts,'sigmaMin',0.02); tcp=getd(opts,'tcpOffset',zeros(3,1));
useR=isfield(target,'R') && ~isempty(target.R);
sol=struct('status','no_convergence','q',[],'posErr',inf,'oriErr',inf,'sigmaMin',0,'candidates',zeros(6,0),'reachable',true);
% Necessary reachability test: distance from the joint-2 origin to the target <= maximum reach.
t=zeros(1,6); for k=1:6, t(k)=norm(m.T0(1:3,4,k)); end
shoulder=m.T0(1:3,4,1)+[0;0;0]; Tz=eye(4); Tz=m.T0(:,:,1); shoulder=Tz(1:3,4);
reach=norm(m.T0(1:3,4,3))+norm(m.T0(1:3,4,4))+norm(m.T0(1:3,4,6))+norm(tcp)+1e-9;
if norm(target.p(:)-shoulder)>reach
    sol.status='unreachable'; sol.reachable=false; return;
end
seeds=[q0 clampq(cfg_home(opts),lo,hi)];
ext_rng('seed',17);
for k=1:nSeeds, seeds(:,end+1)=lo+(hi-lo).*ext_rng('uniform',6); end %#ok<AGROW>
cand=zeros(6,0);
for s=1:size(seeds,2)
    [q,pe,oe,ok]=lm(m,target,useR,clampq(seeds(:,s),lo,hi),lo,hi,posTol,oriTol,tcp);
    if ok, cand(:,end+1)=q; end %#ok<AGROW>
end
if isempty(cand)
    % distinguish a limit problem from an unreachable/non-converging target
    [q,~,~,ok]=lm(m,target,useR,clampq(q0,-2*pi*ones(6,1),2*pi*ones(6,1)),-2*pi*ones(6,1),2*pi*ones(6,1),posTol,oriTol,tcp);
    if ok, sol.status='violates_joint_limits'; sol.qOutside=q; else, sol.status='no_convergence'; end
    return;
end
% unique candidates, ranked by distance from the current configuration (continuity)
keep=true(1,size(cand,2));
for a=1:size(cand,2), for b=1:a-1, if keep(b) && norm(cand(:,a)-cand(:,b))<0.02, keep(a)=false; end, end, end
cand=cand(:,keep); d=sqrt(sum((cand-repmat(q0,1,size(cand,2))).^2,1)); [~,ord]=sort(d); cand=cand(:,ord);
sig=zeros(1,size(cand,2));
for a=1:size(cand,2)
    J=xarm6_jacobian(m,cand(:,a),tcp); if ~useR, J=J(1:3,:); end
    sig(a)=min(svd(J));
end
sol.candidates=cand; sol.candidateSigma=sig; sol.q=cand(:,1); sol.sigmaMin=sig(1);
Tt=xarm6_fk(m,sol.q); p=Tt(1:3,4,6)+Tt(1:3,1:3,6)*tcp; sol.posErr=norm(target.p(:)-p);
sol.oriErr=0; if useR, sol.oriErr=norm(rotvec(target.R*Tt(1:3,1:3,6)')); end
if sig(1)<sMin, sol.status='near_singular'; else, sol.status='ok'; end
end

function [q,pe,oe,ok]=lm(m,target,useR,q,lo,hi,posTol,oriTol,tcp)
lam=1e-2; pe=inf; oe=inf; ok=false; wo=0.5;   % wo: weight on orientation error (rad -> m equivalent)
[e,pe,oe]=err(m,target,useR,q,tcp,wo); cost=e'*e;
for it=1:150
    if pe<posTol && (~useR || oe<oriTol), ok=true; return; end
    J=xarm6_jacobian(m,q,tcp); if useR, J=[J(1:3,:); wo*J(4:6,:)]; else, J=J(1:3,:); end
    improved=false;
    for tries=1:8
        dq=J'*((J*J'+lam^2*eye(size(J,1)))\e);
        qn=min(max(q+dq,lo),hi);
        [en,pen,oen]=err(m,target,useR,qn,tcp,wo);
        if en'*en<cost
            q=qn; e=en; pe=pen; oe=oen; cost=en'*en; lam=max(lam/3,1e-6); improved=true; break;
        else, lam=lam*3; end
    end
    if ~improved, break; end
end
ok=(pe<posTol && (~useR || oe<oriTol));
end
function [e,pe,oe]=err(m,target,useR,q,tcp,wo)
T=xarm6_fk(m,q); p=T(1:3,4,6)+T(1:3,1:3,6)*tcp; ep=target.p(:)-p; pe=norm(ep); oe=0; e=ep;
if useR, eo=rotvec(target.R*T(1:3,1:3,6)'); oe=norm(eo); e=[ep; wo*eo]; end
end
function v=rotvec(R)   % rotation matrix -> axis*angle
c=(trace(R)-1)/2; c=min(1,max(-1,c)); a=acos(c);
if a<1e-9, v=zeros(3,1); return; end
if abs(a-pi)<1e-6
    [~,i]=max(diag(R)); ax=zeros(3,1); ax(i)=sqrt(max((R(i,i)+1)/2,0)); 
    j=mod(i,3)+1; k=mod(i+1,3)+1; ax(j)=R(i,j)/(2*ax(i)+eps); ax(k)=R(i,k)/(2*ax(i)+eps); v=a*ax/norm(ax); return;
end
v=a/(2*sin(a))*[R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)];
end
function q=clampq(q,lo,hi), q=min(max(q(:),lo),hi); end
function h=cfg_home(opts), if isfield(opts,'qHome'), h=opts.qHome(:); else, h=opts.q0(:); end, end
function v=getd(s,f,d), if isfield(s,f), v=s.(f); else, v=d; end, end
