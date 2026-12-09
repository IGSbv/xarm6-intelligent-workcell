function reference_sfun(block)
block.NumDialogPrms=0;
block.NumInputPorts=0; block.NumOutputPorts=2;
block.SetPreCompOutPortInfoToDynamic;
block.OutputPort(1).Dimensions=18; block.OutputPort(2).Dimensions=6;
block.SampleTimes=[0 0];
block.RegBlockMethod('Outputs',@outputs);
end
function outputs(block)
c=simulation_context('get','reference');
block.OutputPort(1).Data=reference_trajectory(block.CurrentTime,c);
d=zeros(6,1);
if block.CurrentTime>=c.disturbance.startTime && block.CurrentTime<c.disturbance.endTime
    d=c.disturbance.amplitude;
end
block.OutputPort(2).Data=d;
end
