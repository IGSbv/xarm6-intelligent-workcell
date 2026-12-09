function live_status_sfun(block)
c=live_context('get','reference');
block.NumDialogPrms=0; block.NumInputPorts=3; block.NumOutputPorts=2;
block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
sizes=[12 18 6];
for k=1:3, block.InputPort(k).Dimensions=sizes(k); block.InputPort(k).DirectFeedthrough=true; end
block.OutputPort(1).Dimensions=4; block.OutputPort(2).Dimensions=1; block.SampleTimes=[c.Ts 0];
block.RegBlockMethod('Outputs',@outputs);
end
function outputs(block)
c=live_context('get','reference'); x=block.InputPort(1).Data; r=block.InputPort(2).Data; raw=block.InputPort(3).Data;
q=x(1:6); dq=x(7:12); error=max(abs(q-r(1:6)));
stop=any(~isfinite([x;r;raw])) || any(q<c.interactive.physicalLower | q>c.interactive.physicalUpper) ...
    || any(abs(dq)>c.sourceVelocityLimit) || error>c.interactive.maxTrackingError;
sat=any(abs(raw)>=c.torqueLimit-1e-8);
block.OutputPort(1).Data=[error*180/pi;max(abs(dq))*180/pi;double(sat);double(stop)];
block.OutputPort(2).Data=double(stop);
end
