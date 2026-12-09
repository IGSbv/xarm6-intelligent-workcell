function nom = ext_make_nominal(m)
%EXT_MAKE_NOMINAL Nominal zero-payload and unit-payload models for the research controllers.
% (Octave surrogate path: struct models consumed by the Octave inverseDynamics shim. In MATLAB the
% Simulink workcell builds nom.base/nom.unit with load_project_robot exactly as the research model.)
nom.base=struct('extModel',m,'mass',0); nom.unit=struct('extModel',m,'mass',1);
end
