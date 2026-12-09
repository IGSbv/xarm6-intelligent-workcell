function files = generate_figures(projectRoot)
%GENERATE_FIGURES Create figures only from persisted run data and CSV metrics.
% Requires results/data/all_runs.mat and a saved metrics summary CSV.
if nargin<1, projectRoot=fileparts(fileparts(mfilename('fullpath'))); end
dataDir=fullfile(projectRoot,'results','data');
figDir=fullfile(projectRoot,'results','figures');
if ~exist(figDir,'dir'), mkdir(figDir); end
src=fullfile(dataDir,'all_runs.mat');
if ~isfile(src), error('generate_figures:MissingData','Run experiments first; missing %s.',src); end
S=load(src,'runs'); runs=S.runs;
if isempty(runs), error('generate_figures:Empty','Saved run set is empty.'); end
files={};
controllers=unique(string({runs.controller}),'stable');
controllerColors=lines(numel(controllers));
scenarios=unique(string({runs.scenario}),'stable');

% Per-scenario joint-error comparison.
for si=1:numel(scenarios)
    ix=find(strcmp(string({runs.scenario}),scenarios(si)));
    if isempty(ix), continue; end
    f=figure('Visible','off','Color','w','Position',[80 80 1200 800]); tl=tiledlayout(3,2,'TileSpacing','compact');
    for j=1:6
        nexttile; hold on; grid on;
        for k=ix
            d=runs(k).data;
            plot(d.t,d.q(:,j)-d.qr(:,j),'DisplayName',char(runs(k).controller),'LineWidth',1.0);
        end
        yline(0,':','HandleVisibility','off'); xlabel('Time (s)'); ylabel(sprintf('e_%d (rad)',j));
        title(sprintf('Joint %d',j));
        if j==1, legend('Location','best','Interpreter','none'); end
    end
    title(tl,sprintf('Joint tracking error: %s',scenarios(si)),'Interpreter','none');
    path=fullfile(figDir,sprintf('tracking_%s.png',safeName(scenarios(si))));
    exportgraphics(f,path,'Resolution',180); close(f); files{end+1}=path; %#ok<AGROW>
end

% Payload estimate trajectories for the adaptive controller.
controllerNames=lower(string({runs.controller}));
adapt=find(contains(controllerNames,'adaptive') | contains(controllerNames,'estimate'));
if ~isempty(adapt)
    f=figure('Visible','off','Color','w','Position',[80 80 1400 1100]); tiledlayout(5,2,'TileSpacing','compact');
    for k=adapt
        nexttile; d=runs(k).data; plot(d.t,d.mhat,'LineWidth',1.1); hold on; grid on;
        mt=d.trueMass; if isscalar(mt), yline(mt,'--k','True mass'); else, yline(mt(1),'--k','True mass'); end
        xlabel('Time (s)'); ylabel('Estimated mass (kg)');
        title(sprintf('%s | true %.2g kg',runs(k).scenario,d.trueMass(1)),'Interpreter','none');
    end
    path=fullfile(figDir,'payload_estimation.png'); exportgraphics(f,path,'Resolution',180); close(f); files{end+1}=path;
end

% Choose a saved run that actually reaches saturation, when available.
isSat=false(1,numel(runs));
for k0=1:numel(runs)
    tl0=runs(k0).cfg.torqueLimit(:)';
    isSat(k0)=any(abs(runs(k0).data.rawTorque)>tl0+1e-8,'all');
end
k=find(isSat,1); if isempty(k), k=1; end
d=runs(k).data;
f=figure('Visible','off','Color','w','Position',[80 80 1200 800]); tl=tiledlayout(3,2,'TileSpacing','compact');
lim=runs(k).cfg.torqueLimit(:)';
for j=1:6
    nexttile; plot(d.t,d.rawTorque(:,j),'Color',[0.8 0.45 0.2],'LineWidth',0.8); hold on;
    plot(d.t,d.tau(:,j),'b','LineWidth',0.9);
    yline(lim(j),'--k'); yline(-lim(j),'--k'); grid on;
    xlabel('Time (s)'); ylabel(sprintf('Joint %d torque (N m)',j));
    if j==1, legend('Requested','Applied','Limits','Location','best'); end
end
title(tl,sprintf('Requested and applied torque: %s / %s',runs(k).scenario,runs(k).controller),'Interpreter','none');
path=fullfile(figDir,'torque_saturation_check.png'); exportgraphics(f,path,'Resolution',180); close(f); files{end+1}=path;

% Prefer a run with a nonzero disturbance for the disturbance trace.
kD=1;
for k0=1:numel(runs)
    if isfield(runs(k0).data,'disturbance') && any(runs(k0).data.disturbance~=0,'all')
        kD=k0; break
    end
end
dD=runs(kD).data;
f=figure('Visible','off','Color','w','Position',[80 80 1200 800]);
if isfield(dD,'disturbance')
    plot(dD.t,dD.disturbance,'LineWidth',0.9); grid on; xlabel('Time (s)'); ylabel('Disturbance torque (N m)');
    title(sprintf('Disturbance: %s / %s',runs(kD).scenario,runs(kD).controller),'Interpreter','none');
else
    plot(dD.t,vecnorm(dD.q-dD.qr,2,2)); grid on; xlabel('Time (s)'); ylabel('Joint error norm (rad)');
end
path=fullfile(figDir,'representative_disturbance.png'); exportgraphics(f,path,'Resolution',180); close(f); files{end+1}=path;

f=figure('Visible','off','Color','w','Position',[80 80 1200 800]);
cartesianScenario=contains(lower(string({runs.scenario})),'cartesian');
kC=find(cartesianScenario & arrayfun(@(r)isfield(r.data,'cartesianPosition') && isfield(r.data,'cartesianReference'),runs),1);
if ~isempty(kC)
    dC=runs(kC).data;
    plot3(dC.cartesianReference(:,1),dC.cartesianReference(:,2),dC.cartesianReference(:,3),'k--','LineWidth',1.5,'DisplayName','Reference'); hold on;
    for kc=find(cartesianScenario)
        dc=runs(kc).data;
        ci=find(controllers==string(runs(kc).controller),1);
        plot3(dc.cartesianPosition(:,1),dc.cartesianPosition(:,2),dc.cartesianPosition(:,3),'LineWidth',1.1,'Color',controllerColors(ci,:),'DisplayName',runs(kc).controller);
    end
    legend('Location','best','Interpreter','none');
    axis equal; xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
    grid on; title('Cartesian circle: reference and actual path');
else
    plot(d.t,vecnorm(d.q-d.qr,2,2)); xlabel('Time (s)'); ylabel('Joint error norm (rad)');
    grid on; title('Joint tracking error (Cartesian scenario not saved)');
end
path=fullfile(figDir,'representative_cartesian_path.png'); exportgraphics(f,path,'Resolution',180); close(f); files{end+1}=path;

metricPath=fullfile(dataDir,'metrics_summary.csv');
if ~isfile(metricPath), metricPath=fullfile(dataDir,'metrics.csv'); end
if isfile(metricPath)
    M=readtable(metricPath,'TextType','string');
    if all(ismember({'Controller','Scenario','JointRMSE_Mean_rad'},M.Properties.VariableNames))
        Y=NaN(numel(scenarios),numel(controllers));
        for si=1:numel(scenarios)
            for ci=1:numel(controllers)
                row=M.Scenario==scenarios(si) & M.Controller==controllers(ci);
                if any(row), Y(si,ci)=M.JointRMSE_Mean_rad(find(row,1)); end
            end
        end
        f=figure('Visible','off','Color','w','Position',[80 80 1600 700]);
        bar(Y,'grouped'); grid on; ylabel('Mean joint RMSE (rad)');
        xticks(1:numel(scenarios)); xticklabels(scenarios); xtickangle(30); set(gca,'TickLabelInterpreter','none');
        legend(cellstr(controllers),'Location','bestoutside','Interpreter','none');
        title('Saved outcomes: infeasible runs retained as failure diagnostics');
        path=fullfile(figDir,'summary_joint_rmse.png'); exportgraphics(f,path,'Resolution',180); close(f); files{end+1}=path;
    end
end
f=figure('Visible','off','Color','w','Position',[80 80 1200 800]); tiledlayout(2,1);
checkScenarios={'payload_4kg','reduced_torque_limits'};
for s=1:2
    nexttile; hold on; grid on;
    for k=find(strcmp({runs.scenario},checkScenarios{s}))
        d=runs(k).data;
        plot(d.t,max(abs(d.dq),[],2),'LineWidth',1.1,'DisplayName',runs(k).controller);
    end
    yline(3.14,'--r','Source joint-speed limit','LineWidth',1.2,'HandleVisibility','off');
    xlabel('Time (s)'); ylabel('Maximum joint speed (rad/s)');
    title(checkScenarios{s},'Interpreter','none'); legend('Interpreter','none','Location','best');
end
path=fullfile(figDir,'feasibility_speed_limits.png'); exportgraphics(f,path,'Resolution',180); close(f); files{end+1}=path;
end

function s=safeName(x)
s=regexprep(char(x),'[^A-Za-z0-9_-]','_');
end

