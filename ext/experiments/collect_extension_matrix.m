function T = collect_extension_matrix(outDir)
%COLLECT_EXTENSION_MATRIX Merge runs/run_NNN.mat into matrix_runs.csv, matrix_summary.csv, matrix_events.txt.
ext_surrogate_setup(); root=ext_root(); if nargin<1, outDir=fullfile(root,'results','extension'); end
files=dir(fullfile(outDir,'runs','run_*.mat')); [~,ix]=sort({files.name}); files=files(ix); R=cell(numel(files),1);
for i=1:numel(files), d=load(fullfile(outDir,'runs',files(i).name)); R{i}=d.o; end
if exist('OCTAVE_VERSION','builtin'), rt=['Octave ' version ' surrogate-RNE-plant']; else, rt=['MATLAB ' version ' surrogate-RNE-plant']; end
nm={'PID','PID+g','CTC_nominal','Payload_adaptive_CTC'};
f=fopen(fullfile(outDir,'matrix_runs.csv'),'w');
fprintf(f,'runtime,group,scenario,mode,controller,payload_true_kg,status,correct_outcome,joint_rmse_rad,cart_rmse_m,min_separation_m,min_self_separation_m,path_length_joint_rad,path_length_tcp_m,completion_time_s,peak_torque_ratio,peak_tau1,peak_tau2,peak_tau3,peak_tau4,peak_tau5,peak_tau6,saturation_time_s,collision_count,payload_est_final_kg,payload_est_error_kg,payload_converge_s,goal_error_rad,replans,plan_wall_s,time_slow_factor,waypoints\n');
rows=zeros(numel(R),1); G=cell(numel(R),1); C=zeros(numel(R),1); OK=false(numel(R),1); COR=false(numel(R),1);
for i=1:numel(R)
    o=R{i}; M=o.metrics; ok=strcmp(o.status,'success'); rejected=strncmp(o.status,'rejected',8);
    if o.expectReject, correct=rejected; else, correct=ok; end
    slow=NaN; wpn=NaN; if ~isempty(o.plan) && isfield(o.plan,'slow') && ~isempty(o.plan.path), slow=o.plan.slow; wpn=size(o.plan.path,2); end
    pk=M.peakTorque; if numel(pk)~=6, pk=nan(6,1); end
    fprintf(f,'"%s",%s,"%s",%d,%s,%.3f,"%s",%d,%s\n',rt,o.group,o.scnName,o.mode,nm{o.mode},o.payload,o.status,correct,nums([M.jointRMSE M.cartRMSE M.minSeparation M.minSelfSeparation M.pathLengthJoint M.pathLengthTcp M.completionTime M.peakTorqueRatio pk' M.saturationTime M.collisionCount M.payloadEstFinal M.payloadEstError M.payloadConvergeTime M.goalError o.replansSafe o.planWallS slow wpn]));
    G{i}=o.group; if ~isempty(strfind(o.scnName,'ABLATION')), G{i}=[o.group '_ablation']; end; C(i)=o.mode; OK(i)=ok; COR(i)=correct;
end
fclose(f);
% group x controller summary. Tracking/safety means are over ALL executed runs (failed runs included, rejected
% runs have no motion); completion time is over successful runs only. Failures are never dropped.
f=fopen(fullfile(outDir,'matrix_summary.csv'),'w');
fprintf(f,'group,controller,runs,executed,successes,rejected,correct_outcomes,failure_rate,runs_with_collision,mean_joint_rmse_rad,mean_cart_rmse_m,min_separation_m,mean_peak_torque_ratio,mean_saturation_s,mean_completion_s_successes,mean_final_goal_error_rad,mean_payload_est_error_kg,mean_path_len_tcp_m\n');
ug=unique(G);
for a=1:numel(ug), for mo=1:4
    idx=find(strcmp(G,ug{a}) & C==mo); if isempty(idx), continue; end
    ex=idx(arrayfun(@(k) ~isnan(R{k}.metrics.jointRMSE),idx)); sidx=idx(OK(idx)); rej=sum(arrayfun(@(k) strncmp(R{k}.status,'rejected',8),idx));
    ncol=0; for k=ex', ncol=ncol+(R{k}.metrics.collisionCount>0); end
    ms=@(ids,fld) meanf(R,ids,fld); mins=NaN; if ~isempty(ex), mins=min(arrayfun(@(k) R{k}.metrics.minSeparation,ex)); end
    fprintf(f,'%s,%s,%d,%d,%d,%d,%d,%.3f,%d,%s\n',ug{a},nm{mo},numel(idx),numel(ex),numel(sidx),rej,sum(COR(idx)),1-sum(COR(idx))/numel(idx),ncol,nums([ms(ex,'jointRMSE') ms(ex,'cartRMSE') mins ms(ex,'peakTorqueRatio') ms(ex,'saturationTime') ms(sidx,'completionTime') ms(ex,'goalError') ms(ex,'payloadEstError') ms(ex,'pathLengthTcp')]));
end, end
fclose(f);
f=fopen(fullfile(outDir,'matrix_events.txt'),'w');
for i=1:numel(R), fprintf(f,'%s | %s\n',R{i}.scnName,R{i}.status); for k=1:numel(R{i}.events), fprintf(f,'    %s\n',R{i}.events{k}); end, end
fclose(f); T=R;
fprintf('collected %d runs; correct outcomes %d/%d\n',numel(R),sum(COR),numel(R));
end
function v=meanf(R,idx,fld), if isempty(idx), v=NaN; return; end, x=zeros(numel(idx),1); for k=1:numel(idx), x(k)=R{idx(k)}.metrics.(fld); end, v=mean(x(~isnan(x))); if isempty(v)||all(isnan(x)), v=NaN; end, end
function s=nums(v), c=cell(1,numel(v)); for k=1:numel(v), if isnan(v(k)), c{k}='NaN'; else, c{k}=sprintf('%.6g',v(k)); end, end, s=strjoin(c,','); end
