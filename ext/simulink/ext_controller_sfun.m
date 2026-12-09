function ext_controller_sfun(block)
% Research controller wrapper (control_output/control_update are UNMODIFIED). Dialog parameter = mode:
% 1 PID, 3 nominal computed torque, 4 payload-adaptive computed torque. Mirrors models/controller_sfun.m.
% The context contains no plant information. exercised headless in MATLAB R2026a.
block.NumDialogPrms=1; block.DialogPrmsTunable={'Nontunable'};
c=workcell_context('get','controller');
block.NumInputPorts=3; block.NumOutputPorts=2; block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
sizes=[12 18 6]; for k=1:3, block.InputPort(k).Dimensions=sizes(k); block.InputPort(k).DirectFeedthrough=(k~=3); end
block.OutputPort(1).Dimensions=6; block.OutputPort(2).Dimensions=2; block.SampleTimes=[c.cfg.Ts 0];
block.RegBlockMethod('PostPropagationSetup',@post); block.RegBlockMethod('InitializeConditions',@initial);
block.RegBlockMethod('Outputs',@outputs); block.RegBlockMethod('Update',@update);
end
function post(block)
c=workcell_context('get','controller'); s=initial_controller_state(c.q0,c.cfg);
block.NumDworks=1; block.Dwork(1).Name='controller_state'; block.Dwork(1).Dimensions=numel(s);
block.Dwork(1).DatatypeID=0; block.Dwork(1).Complexity='Real'; block.Dwork(1).UsedAsDiscState=true;
end
function initial(block), c=workcell_context('get','controller'); block.Dwork(1).Data=initial_controller_state(c.q0,c.cfg); end
function outputs(block)
c=workcell_context('get','controller'); x=block.InputPort(1).Data; s=block.Dwork(1).Data;
cmd=control_output(block.DialogPrm(1).Data,x(1:6),x(7:12),block.InputPort(2).Data,s,c.nom,c.cfg);
block.OutputPort(1).Data=cmd; block.OutputPort(2).Data=[s(25);norm(s(1:6))];
end
function update(block)
c=workcell_context('get','controller'); x=block.InputPort(1).Data; tau=block.InputPort(3).Data;
block.Dwork(1).Data=control_update(block.DialogPrm(1).Data,x(1:6),x(7:12),tau,block.InputPort(2).Data,block.Dwork(1).Data,c.nom,c.cfg,tau);
end
