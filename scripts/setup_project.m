function cfg = setup_project()
% Add only project-local paths; no global settings or downloads.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'scripts'),fullfile(root,'controllers'),fullfile(root,'config'),fullfile(root,'models'));
folders={'results/data','results/figures','results/logs','docs','models'};
for k=1:numel(folders)
    if ~isfolder(fullfile(root,folders{k})), mkdir(fullfile(root,folders{k})); end
end
assert(~isempty(ver('robotics')),'Robotics System Toolbox is required.');
assert(license('test','Robotics_System_Toolbox'),'Robotics license unavailable.');
assert(license('test','SIMULINK'),'Simulink license unavailable.');
cfg=project_config(root);
rng(cfg.seed,'twister');
prepare_simulation(cfg,1);
fprintf('Project %s | MATLAB %s | seed %d\n',root,version,cfg.seed);
end
