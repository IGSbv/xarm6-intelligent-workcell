function live_reference_sfun(block)
c=live_context('get','reference');
block.NumDialogPrms=0; block.NumInputPorts=3; block.NumOutputPorts=1;
block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
for k=1:3, block.InputPort(k).Dimensions=1; block.InputPort(k).DirectFeedthrough=true; end
block.InputPort(1).Dimensions=6; block.OutputPort(1).Dimensions=18;
block.SampleTimes=[c.Ts 0];
block.RegBlockMethod('PostPropagationSetup',@post);
block.RegBlockMethod('InitializeConditions',@initial);
block.RegBlockMethod('Outputs',@outputs); block.RegBlockMethod('Update',@update);
end
function post(block)
block.NumDworks=1; block.Dwork(1).Name='reference_state'; block.Dwork(1).Dimensions=18;
block.Dwork(1).DatatypeID=0; block.Dwork(1).Complexity='Real'; block.Dwork(1).UsedAsDiscState=true;
end
function initial(block)
c=live_context('get','reference'); block.Dwork(1).Data=[c.q0;zeros(12,1)];
end
function outputs(block)
c=live_context('get','reference');
[~,r]=jog_reference_step(block.InputPort(1).Data,block.InputPort(2).Data,block.InputPort(3).Data,block.Dwork(1).Data,c);
block.OutputPort(1).Data=r;
end
function update(block)
c=live_context('get','reference');
next=jog_reference_step(block.InputPort(1).Data,block.InputPort(2).Data,block.InputPort(3).Data,block.Dwork(1).Data,c);
block.Dwork(1).Data=next;
end
