function A = ext_build_acm(m,cfg,root,outFile)
%EXT_BUILD_ACM Allowed-collision link pairs from sampling (MoveIt-style, deterministic).
% Non-adjacent link pairs whose sphere covers overlap in the zero/home poses or in >=95% of
% random in-envelope configurations are disabled (cover overlap, not physical contact).
if nargin<3||isempty(root), root=ext_root(); end
if nargin<4, outFile=fullfile(root,'ext','data','acm_link_pairs.csv'); end
if exist(outFile,'file'), delete(outFile); end
ctx=ext_collision_ctx(m,root); w=ext_world('default');
n=numel(ctx.r); ext_rng('seed',2026); N=2000;
cnt=zeros(7,7); tot=0; Q=zeros(6,N+2); Q(:,1)=zeros(6,1); Q(:,2)=cfg.q0;
for k=1:N, Q(:,k+2)=cfg.ext.qLower+(cfg.ext.qUpper-cfg.ext.qLower).*ext_rng('uniform',6); end
always=false(7,7);
for k=1:size(Q,2)
    [~,info]=ext_clearance(ctx,w,Q(:,k),false); P=info.P; r=ctx.r;
    hit=false(7,7);
    for s=1:n-1
        for t=s+1:n
            la=ctx.link(s); lb=ctx.link(t); if abs(la-lb)<2, continue; end
            if norm(P(s,:)-P(t,:))<r(s)+r(t), hit(min(la,lb)+1,max(la,lb)+1)=true; end
        end
    end
    if k<=2, always=always|hit; else, cnt=cnt+hit; tot=tot+1; end
end
dis=always|(cnt/tot>=0.95); A=zeros(0,2);
for a=0:5, for b=a+2:6, if dis(a+1,b+1), A(end+1,:)=[a b]; end, end, end %#ok<AGROW>
fid=fopen(outFile,'w'); if ~isempty(A), fprintf(fid,'%d,%d\n',A'); end, fclose(fid);
end
