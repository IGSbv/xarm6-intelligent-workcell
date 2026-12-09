% Read-only environment and license inspection. Run from project root.
root = fileparts(fileparts(mfilename('fullpath')));
if ~exist(fullfile(root,'results','logs'),'dir'), mkdir(fullfile(root,'results','logs')); end
diary(fullfile(root,'results','logs','environment.txt'));
fprintf('MATLAB_EXECUTION_CONFIRMED\n');
fprintf('Version: %s\nRelease: %s\nComputer: %s\nRoot: %s\n',version,version('-release'),computer,matlabroot);
products=ver;
for k=1:numel(products), fprintf('PRODUCT %s | %s | %s\n',products(k).Name,products(k).Version,products(k).Release); end
features = {'MATLAB','SIMULINK','Robotics_System_Toolbox','Simscape','SimMechanics','Control_Toolbox'};
for k=1:numel(features)
    fprintf('LICENSE %s = %d\n',features{k},license('test',features{k}));
end
names = {'sim','new_system','rigidBodyTree','importrobot','massMatrix','inverseDynamics','forwardDynamics','velocityProduct','gravityTorque','inverseKinematics','geometricJacobian','ss','smimport'};
for k=1:numel(names), fprintf('FUNCTION %s: %s\n',names{k},which(names{k})); end
try
    load_system('simulink');
    blocks = {'simulink/User-Defined Functions/S-Function','simulink/Continuous/Integrator','simulink/Sinks/To Workspace','simulink/Discrete/Zero-Order Hold'};
    for k=1:numel(blocks), fprintf('BLOCK %s: %s\n',blocks{k},get_param(blocks{k},'BlockType')); end
catch ME
    fprintf('BLOCK_CHECK_FAILED: %s\n',getReport(ME,'extended','hyperlinks','off'));
end
diary off;
