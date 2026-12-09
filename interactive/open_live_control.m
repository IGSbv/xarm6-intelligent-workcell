function open_live_control()
% Opens the native dashboard. Press the Simulink Run button to begin.
cfg=live_config(); mdl='xarm6_live_control'; root=cfg.root;
path=fullfile(root,'models',[mdl '.slx']);
if ~isfile(path), build_live_model(cfg); else, load_system(path); init_live_control(mdl,cfg); end
set_param(mdl,'StopTime','inf','EnablePacing','on','PacingRate','1');
open_system(mdl); set_param(mdl,'ZoomFactor','FitSystem');
fprintf('Live dashboard ready. Press Run, then move the six joint sliders.\n');
end
