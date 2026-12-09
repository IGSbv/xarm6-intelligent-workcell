function probe_interactive_api()
root=fileparts(fileparts(mfilename('fullpath'))); addpath(fullfile(root,'scripts')); setup_project;
diary(fullfile(root,'results','logs','interactive_api_probe.txt'));
fprintf('DESKTOP INTERACTIVE API PROBE %s\n',version);
features={'Simulink_Desktop_Real_Time','Real-Time_Win_Target','xPC_Target','MATLAB_Coder','Real-Time_Workshop'};
for k=1:numel(features), fprintf('FEATURE %s = %d\n',features{k},license('test',features{k})); end
disp(mex.getCompilerConfigurations('C++','Selected'));
load_system('simulink'); load_system('simulink_hmi_blocks');
disp(find_system('simulink_hmi_blocks','SearchDepth',1,'Type','Block'));
mdl='interactive_api_probe'; new_system(mdl);
add_block('simulink/Sources/Constant',[mdl '/Target'],'Value','0');
for type={'Slider','Rocker Switch','Display','Lamp'}
    try
        p=[mdl '/' strrep(type{1},' ','_')]; add_block(['simulink_hmi_blocks/' type{1}],p);
        fprintf('BLOCK %s\n',type{1}); disp(fieldnames(get_param(p,'DialogParameters')));
        if strcmp(type{1},'Slider'), disp(get_param(p,'Limits')); end
    catch ME, fprintf('PROBE_BLOCK_ERROR %s\n',ME.message); end
end
s=Simulink.HMI.ParamSourceInfo; s.BlockPath=Simulink.BlockPath([mdl '/Target']); s.ParamName='Value';
set_param([mdl '/Slider'],'Binding',s);
fprintf('SLIDER_BINDING_PASSED\n');
set_param(mdl,'EnablePacing','on','PacingRate','1'); fprintf('PACING_CONFIG_PASSED\n');
disp(get_param([mdl '/Rocker_Switch'],'Values'));
close_system(mdl,0); diary off;
end
