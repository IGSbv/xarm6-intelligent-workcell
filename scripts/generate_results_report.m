function generate_results_report(root)
% Generate a concise measured report directly from saved CSV/JSON outputs.
if nargin<1, root=fileparts(fileparts(mfilename('fullpath'))); end
M=readtable(fullfile(root,'results','data','metrics_summary.csv'),'TextType','string');
fid=fopen(fullfile(root,'docs','measured_results.md'),'w'); cleanup=onCleanup(@()fclose(fid));
fprintf(fid,'# Measured MATLAB/Simulink results\n\n');
fprintf(fid,'Generated from `results/data/metrics_summary.csv` (%d held-out runs). Joint RMSE is the mean of six individual joint RMSEs. All controller and plant settings are saved per run.\n\n',height(M));
F=readtable(fullfile(root,'results','data','feasibility_summary.csv'),'TextType','string');
fprintf(fid,'%d/%d cases meet the checked position/speed/tracking criteria; %d are **INFEASIBLE** failure outcomes. Torque saturation is enforced; hard-stop contact and a velocity governor are omitted. Values beyond the joint domain are diagnostic mathematical extrapolations, not physically verified tracking.\n\n',sum(F.Status=="FEASIBLE"),height(F),sum(F.Status=="INFEASIBLE"));
fprintf(fid,'| Scenario | Controller | Status | Joint RMSE (rad) | Cartesian RMSE (mm) | Max joint error (rad) | Saturation fraction | Final mass error (kg) |\n');
fprintf(fid,'|---|---|---|---:|---:|---:|---:|---:|\n');
for k=1:height(M)
    status=F.Status(F.Scenario==M.Scenario(k) & F.Controller==M.Controller(k));
    fprintf(fid,'| %s | %s | %s | %.6g | %.6g | %.6g | %.5g | %.6g |\n',...
        M.Scenario(k),M.Controller(k),status,M.JointRMSE_Mean_rad(k),1000*M.CartesianPositionRMSE_m(k),...
        M.JointMaxAbsError_rad(k),M.SaturationFraction(k),M.PayloadMassEstimateFinalError_kg(k));
end
failurePath=fullfile(root,'results','data','failure_sensitivity.csv');
if isfile(failurePath)
    Q=readtable(failurePath,'TextType','string');
    fprintf(fid,'\n## Failure-case step refinement\n\n| Scenario | Controller | Peak speed at 5 ms (rad/s) | Peak speed at 2.5 ms (rad/s) | Failure persists |\n|---|---|---:|---:|---:|\n');
    for k=1:height(Q)
        fprintf(fid,'| %s | %s | %.6g | %.6g | %d |\n',Q.Scenario(k),Q.Controller(k),Q.CoarseMaxSpeed_rad_s(k),Q.FineMaxSpeed_rad_s(k),Q.FailurePersists(k));
    end
end
fprintf(fid,'\n`NaN` mass metrics belong to controllers without an online mass estimator. Recovery is only evaluated for a nonzero disturbance and requires all six errors below 0.02 rad for 0.5 s. Payload convergence requires error below 0.025 kg through the remaining run for at least 0.5 s.\n\n');
fprintf(fid,'## Solver sensitivity\n\n');
T=readtable(fullfile(root,'results','data','solver_sensitivity.csv'),'TextType','string');
fprintf(fid,'Same 10 ms controller/sensor sampling and seed; only the continuous solver integration step is halved.\n\n| Controller | RMSE at coarse step | RMSE at fine step | Maximum path difference (rad) |\n|---|---:|---:|---:|\n');
for k=1:height(T)
    fprintf(fid,'| %s | %.6g | %.6g | %.6g |\n',T.Controller(k),T.CoarseJointRMSE_rad(k),T.FineJointRMSE_rad(k),T.MaxJointPathDifference_rad(k));
end
fprintf(fid,'\nSquared torque integral is a control-effort index, not energy. Estimator confidence and convergence are conditional on the nominal model, torque/encoder sensor assumptions, payload attachment and excitation. See `results_analysis.md` and the technical report for interpretation and limitations.\n');
end
