% Open the intelligent xArm6 workcell (simulation only). Model build and headless simulation were run in MATLAB R2026a; the interactive Dashboard and 3-D view are not separately verified.
workcellRoot=fileparts(mfilename('fullpath')); addpath(fullfile(workcellRoot,'ext','simulink'));
if ~isfile(fullfile(workcellRoot,'models','xarm6_workcell.slx')), build_workcell_model; end
init_workcell('xarm6_workcell'); open_system(fullfile(workcellRoot,'models','xarm6_workcell.slx'));
