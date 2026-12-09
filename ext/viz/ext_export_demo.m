function ext_export_demo(runFile,tag,outDir)
%EXT_EXPORT_DEMO Export an executed run (log + link-sphere/joint geometry per frame) for rendering.
% Everything exported comes from the saved simulation log; nothing is synthesised.
ext_surrogate_setup(); root=ext_root(); m=xarm6_model(root); d=load(runFile); o=d.o; L=o.log; step=5;
fr=1:step:numel(L.t); ctx0=ext_collision_ctx(m,root,struct('padding',0,'payload',0)); ctx1=ext_collision_ctx(m,root,struct('padding',0,'payload',1));
w=ext_world('default'); stn={'EXECUTING','DECELERATING','REPLANNING','SETTLING','DONE','FAILED'};
f=fopen(fullfile(outDir,[tag '_frames.csv']),'w'); fprintf(f,'frame,t,state,mhat,payload_true,clearance,track_err_deg,tau_ratio,p_x,p_y,p_z,pr_x,pr_y,pr_z\n');
g=fopen(fullfile(outDir,[tag '_geom.csv']),'w'); fprintf(g,'frame,kind,idx,x,y,z,r\n');
tl=[50;50;32;20;20;20];
for k=1:numel(fr)
    i=fr(k); q=L.q(:,i); if L.pay(i)>0, ctx=ctx1; else, ctx=ctx0; end
    [~,info]=ext_clearance(ctx,w,q,false); T=xarm6_fk(m,q);
    fprintf(f,'%d,%.3f,%s,%.4f,%.3f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n',k-1,L.t(i),stn{L.st(i)},L.mhat(i),L.pay(i),L.clr(i),max(abs(L.q(:,i)-L.qr(:,i)))*180/pi,max(abs(L.tau(:,i))./tl),L.p(:,i),L.pr(:,i));
    P=info.P; for s=1:size(P,1), fprintf(g,'%d,sphere,%d,%.5f,%.5f,%.5f,%.5f\n',k-1,s,P(s,:),ctx.r(s)); end
    pts=[0 0 0; squeeze(T(1:3,4,:))']; for s=1:size(pts,1), fprintf(g,'%d,joint,%d,%.5f,%.5f,%.5f,0\n',k-1,s,pts(s,:)); end
end
fclose(f); fclose(g);
end
