function [path,info] = ext_rrt_connect(ctx,world,qs,qg,lo,hi,opts)
%EXT_RRT_CONNECT Joint-space RRT-Connect (Kuffner & LaValle, 2000), implemented from base MATLAB.
% opts: step (rad, 0.35), maxIter (4000), seed (1). Returns path (6xK, start->goal) or [] with
% info.status = 'ok' | 'no_path'. Every tree edge is validated with ext_edge_valid.
step=getd(opts,'step',0.35); maxIter=getd(opts,'maxIter',4000); ext_rng('seed',getd(opts,'seed',1));
qs=qs(:); qg=qg(:); info=struct('status','no_path','iterations',0,'nodes',0);
if ext_edge_valid(ctx,world,qs,qg)
    path=[qs qg]; info.status='ok'; return;
end
A.q=qs; A.p=0; B.q=qg; B.p=0; swapped=false; path=[];
for it=1:maxIter
    qr=lo+(hi-lo).*ext_rng('uniform',6);
    [A,na,st]=extend(ctx,world,A,qr,step);
    if st~=0   % not trapped: try to connect the other tree to the new node
        qn=A.q(:,na); [B,nb,st2]=connect(ctx,world,B,qn,step);
        if st2==1
            pa=trace(A,na); pb=trace(B,nb);          % root_A..na and root_B..nb (nb coincides with na)
            full=[pa pb(:,end:-1:1)];                  % root_A -> root_B
            if swapped, full=full(:,end:-1:1); end     % A is the goal tree after an odd number of swaps
            keep=[true sqrt(sum(diff(full,1,2).^2,1))>1e-9]; path=full(:,keep);
            info.status='ok'; info.iterations=it; info.nodes=size(A.q,2)+size(B.q,2); return;
        end
    end
    T=A; A=B; B=T; swapped=~swapped;
end
info.iterations=maxIter; info.nodes=size(A.q,2)+size(B.q,2);
end
function [T,idx,st]=extend(ctx,world,T,qt,step)
d=sum((T.q-repmat(qt,1,size(T.q,2))).^2,1); [~,i]=min(d); qn=T.q(:,i); v=qt-qn; L=norm(v);
if L<1e-12, idx=i; st=1; return; end
if L<=step, qnew=qt; st=1; else, qnew=qn+step*v/L; st=2; end
if ext_edge_valid(ctx,world,qn,qnew)
    T.q(:,end+1)=qnew; T.p(end+1)=i; idx=size(T.q,2);
else, st=0; idx=0; end
end
function [T,idx,st]=connect(ctx,world,T,qt,step)
st=2; idx=0;
while st==2, [T,idx,st]=extend(ctx,world,T,qt,step); end
end
function p=trace(T,i)
p=T.q(:,i); while T.p(i)~=0, i=T.p(i); p(:,end+1)=T.q(:,i); end %#ok<AGROW>
p=p(:,end:-1:1);
end
function v=getd(s,f,d), if isfield(s,f), v=s.(f); else, v=d; end, end
