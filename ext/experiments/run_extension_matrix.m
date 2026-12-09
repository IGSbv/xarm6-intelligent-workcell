function run_extension_matrix(outDir,i0,i1)
%RUN_EXTENSION_MATRIX Execute scenarios i0..i1 (default all); each run is saved to runs/run_NNN.mat so the
% matrix can be executed in resumable chunks. Then call collect_extension_matrix to build CSV/summary.
% In Octave this runs the SURROGATE simulator (independent RNE plant; see ext_sim_run). Every number
% comes from an executed run; nothing is fabricated or copied from the research results.
ext_surrogate_setup(); root=ext_root(); if nargin<1, outDir=fullfile(root,'results','extension'); end
rd=fullfile(outDir,'runs'); if ~exist(rd,'dir'), mkdir(rd); end
m=xarm6_model(root); cfg=ext_config(root); S=ext_scenarios(m,cfg); if nargin<2, i0=1; end; if nargin<3, i1=numel(S); end
plans=struct();
for i=i0:min(i1,numel(S))
    s=S(i); key=matlab_key(s.planKey); sc=s.scn;
    if ~isfield(plans,key)                 % one shared plan per world/payload geometry/limits
        po=struct('payload',sc.payload,'mass',cfg.ext.planPayloadMass,'seed',sc.seed); pf=sc.planOpts; fn=fieldnames(pf);
        for k=1:numel(fn), po.(fn{k})=pf.(fn{k}); end
        c2=cfg; if isfield(sc,'torqueLimit'), c2.torqueLimit=sc.torqueLimit; end
        tic; plans.(key)=ext_plan(m,c2,sc.world,sc.qStart,sc.goal,po); plans.([key '_wall'])=toc;
    end
    sc.plan=plans.(key); tic; o=ext_sim_run(m,cfg,sc); wall=toc;
    o.group=s.group; o.scnName=s.name; o.expectReject=s.expectReject; o.simWallS=wall; o.planWallS=plans.([key '_wall']); o.index=i;
    o.plan.traj=[]; save(fullfile(rd,sprintf('run_%03d.mat',i)),'o','-v7');
    fprintf('[%2d/%d] %-62s %-30s RMSE %.2e minSep %+.3f coll %d (%.1fs)\n',i,numel(S),sc.name,o.status,o.metrics.jointRMSE,o.metrics.minSeparation,o.metrics.collisionCount,wall);
end
end
function k=matlab_key(s), k=['k_' regexprep(s,'[^A-Za-z0-9]','_')]; end
function write_outputs_unused(outDir,R,rt,cfg) %#ok<DEFNU>
names={'Controller','PID','PID+g','CTC_nominal','Payload_adaptive_CTC'}; mn=@(k) names{k+1}; if true, mn=@(k) ifnames(k); end
f=fopen(fullfile(outDir,'matrix_runs.csv'),'w');
fprintf(f,'runtime,group,scenario,mode,controller,payload_true_kg,status,correct_outcome,joint_rmse_rad,cart_rmse_m,min_separation_m,min_self_separation_m,path_length_joint_rad,path_length_tcp_m,completion_time_s,peak_torque_ratio,peak_tau1,peak_tau2,peak_tau3,peak_tau4,peak_tau5,peak_tau6,saturation_time_s,collision_count,payload_est_final_kg,payload_est_error_kg,payload_converge_s,goal_error_rad,replans,plan_wall_s,time_slow_factor,waypoints\n');
for i=1:numel(R)
    o=R{i}; M=o.metrics; ok=strcmp(o.status,'success'); rejected=strncmp(o.status,'rejected',8);
    if o.expectReject, correct=rejected; else, correct=ok; end
    slow=NaN; wpn=NaN; if ~isempty(o.plan) && isfield(o.plan,'slow') && ~isempty(o.plan.traj), slow=o.plan.slow; wpn=size(o.plan.path,2); end
    pk=M.peakTorque; if numel(pk)~=6, pk=nan(6,1); end
    fprintf(f,'"%s",%s,"%s",%d,%s,%.3f,"%s",%d,%s\n',rt,o.group,o.scnName,o.mode,mn(o.mode),o.payload,o.status,correct,nums([M.jointRMSE M.cartRMSE M.minSeparation M.minSelfSeparation M.pathLengthJoint M.pathLengthTcp M.completionTime M.peakTorqueRatio pk' M.saturationTime M.collisionCount M.payloadEstFinal M.payloadEstError M.payloadConvergeTime M.goalError o.replansSafe o.planWallS slow wpn]));
end
fclose(f);
end
function s=nums(v), c=cell(1,numel(v)); for k=1:numel(v), if isnan(v(k)), c{k}='NaN'; else, c{k}=sprintf('%.6g',v(k)); end, end, s=strjoin(c,','); end
function s=ifnames(k), n={'PID','PIDg','CTCnominal','AdaptiveCTC'}; s=n{k}; end
