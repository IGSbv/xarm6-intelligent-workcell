% One-click entry point; run from any working directory.
projectRoot=fileparts(mfilename('fullpath'));
addpath(fullfile(projectRoot,'scripts'));
runs=run_all_experiments();
