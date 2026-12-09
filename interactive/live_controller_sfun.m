function live_controller_sfun(block)
c=live_context('get','controller');
block.NumDialogPrms=0; block.NumInputPorts=2; block.NumOutputPorts=1;
block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions=12; block.InputPort(2).Dimensions=18;
block.InputPort(1).DirectFeedthrough=true; block.InputPort(2).DirectFeedthrough=true;
block.OutputPort(1).Dimensions=6; block.SampleTimes=[c.cfg.Ts 0];
block.RegBlockMethod('Outputs',@outputs);
end
function outputs(block)
c=live_context('get','controller'); x=block.InputPort(1).Data; r=block.InputPort(2).Data;
q=x(1:6); dq=x(7:12);
v=r(13:18)+c.cfg.controller.ctcKd.*(r(7:12)-dq)+c.cfg.controller.ctcKp.*(r(1:6)-q);
f=c.cfg.friction.viscous.*dq+c.cfg.friction.coulomb.*tanh(dq/c.cfg.friction.smoothingVelocity);
% One inverse-dynamics call; same standard nominal computed-torque PD law.
block.OutputPort(1).Data=inverseDynamics(c.robot,q,dq,v)+f;
end
