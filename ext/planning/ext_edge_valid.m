function [ok,minClear] = ext_edge_valid(ctx,world,qa,qb)
%EXT_EDGE_VALID Collision check of the straight joint-space segment qa->qb by conservative advancement.
% A sphere centre moves at most B*dt (B = sum_j |dq_j| R_j) over a parameter step dt, so stepping by
% dt = d/B (d = current clearance; self pairs use d/2 because both spheres move) cannot skip an
% overlap of the sphere covers. Clearance is relative to ctx.padding (environment). Segments whose
% clearance falls below 1 mm are rejected.
qa=qa(:); qb=qb(:); dqv=abs(qb-qa); B=max(dqv'*ctx.Rj,1e-12); t=0; minClear=inf; ok=true; iter=0;
while true
    q=qa+t*(qb-qa); [~,info]=ext_clearance(ctx,world,q,true);
    d=min(info.env,info.self/2); minClear=min(minClear,min(info.env,info.self));
    if d<1e-3, ok=false; return; end
    if t>=1, return; end
    t=min(1,t+max(0.9*d/B,1e-4)); iter=iter+1;
    if iter>5000, ok=false; return; end
end
end
