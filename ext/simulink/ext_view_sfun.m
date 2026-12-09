function ext_view_sfun(block)
% Live 3-D workcell viewer driven by the Simulink plant state (low rate). not separately verified in MATLAB.
cfg=workcell_context('get','cfg'); block.NumDialogPrms=0; block.NumInputPorts=3; block.NumOutputPorts=0; block.SetPreCompInpPortInfoToDynamic;
sz=[12 8 2]; for k=1:3, block.InputPort(k).Dimensions=sz(k); block.InputPort(k).DirectFeedthrough=true; end
block.SampleTimes=[0.1 0]; block.RegBlockMethod('Start',@(~) ext_view('start')); block.RegBlockMethod('Outputs',@outputs); block.RegBlockMethod('Terminate',@(~) ext_view('stop'));
end
function outputs(block)
est=block.InputPort(3).Data; ext_view('update',block.InputPort(1).Data,block.InputPort(2).Data,est(1),est(2));
end
