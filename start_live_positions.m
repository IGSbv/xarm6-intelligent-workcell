% Open the live xArm6 jog model plus the POS 1..POS 10 button panel. Press Run in the model, then click a position.
liveProjectRoot=fileparts(mfilename('fullpath'));
addpath(fullfile(liveProjectRoot,'interactive'));
open_live_control; live_positions();
