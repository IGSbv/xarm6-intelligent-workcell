function controller_sfun(block)
% Sampled controller. The retrieved context deliberately excludes true plant.
c=simulation_context('get','controller');
block.NumDialogPrms=0;
block.NumInputPorts=3; block.NumOutputPorts=2;
block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
sizes=[12 18 6];
for k=1:3
    block.InputPort(k).Dimensions=sizes(k);
    block.InputPort(k).DirectFeedthrough=(k~=3);
end
block.OutputPort(1).Dimensions=6; block.OutputPort(2).Dimensions=2;
block.SampleTimes=[c.cfg.Ts 0];
block.RegBlockMethod('PostPropagationSetup',@postsetup);
block.RegBlockMethod('InitializeConditions',@initialize);
block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Update',@update);
end
function postsetup(block)
c=simulation_context('get','controller');
s=initial_controller_state(c.q0,c.cfg);
block.NumDworks=1; block.Dwork(1).Name='controller_state';
block.Dwork(1).Dimensions=numel(s); block.Dwork(1).DatatypeID=0;
block.Dwork(1).Complexity='Real'; block.Dwork(1).UsedAsDiscState=true;
end
function initialize(block)
c=simulation_context('get','controller');
block.Dwork(1).Data=initial_controller_state(c.q0,c.cfg);
end
function [c,q,dq,torqueNoise]=measurement(block)
c=simulation_context('get','controller');
i=min(size(c.noise,1),max(1,round(block.CurrentTime/c.cfg.Ts)+1));
x=block.InputPort(1).Data;
q=x(1:6)+c.noise(i,1:6)'; dq=x(7:12)+c.noise(i,7:12)';
torqueNoise=c.noise(i,13:18)';
end
function outputs(block)
[c,q,dq]=measurement(block);
state=block.Dwork(1).Data;
cmd=control_output(c.mode,q,dq,block.InputPort(2).Data,state,c.nom,c.cfg);
block.OutputPort(1).Data=cmd;
block.OutputPort(2).Data=[state(25);norm(state(1:6))];
end
function update(block)
[c,q,dq,noise]=measurement(block);
s=control_update(c.mode,q,dq,block.InputPort(3).Data,block.InputPort(2).Data,block.Dwork(1).Data,c.nom,c.cfg,block.InputPort(3).Data+noise);
block.Dwork(1).Data=s;
end
