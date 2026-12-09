% Run this file to open the simulated xArm6 controls in Simulink.
liveProjectRoot=fileparts(mfilename('fullpath'));
addpath(fullfile(liveProjectRoot,'interactive'));
open_live_control;
