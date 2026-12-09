function ext_surrogate_setup()
%EXT_SURROGATE_SETUP Put project, research controllers and (Octave only) the dynamics shim on the path.
r=ext_root(); addpath(genpath(fullfile(r,'ext'))); addpath(fullfile(r,'controllers'),fullfile(r,'config'));
shim=fullfile(r,'ext','tests','octave_shims');
if exist('OCTAVE_VERSION','builtin'), addpath(shim); else, if contains(path,shim), rmpath(shim); end, end   % MATLAB must use the real inverseDynamics
end
