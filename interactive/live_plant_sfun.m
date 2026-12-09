function live_plant_sfun(block)
block.NumDialogPrms=0; block.NumInputPorts=1; block.NumOutputPorts=1;
block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions=6; block.InputPort(1).DirectFeedthrough=false;
block.OutputPort(1).Dimensions=12; block.NumContStates=12; block.SampleTimes=[0 0];
block.RegBlockMethod('InitializeConditions',@initial); block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Derivatives',@derivatives);
end
function initial(block)
p=live_context('get','plant'); block.ContStates.Data=[p.cfg.q0;zeros(6,1)];
end
function outputs(block), block.OutputPort(1).Data=block.ContStates.Data; end
function derivatives(block)
p=live_context('get','plant'); x=block.ContStates.Data; dq=x(7:12); f=p.cfg.friction;
tauF=p.cfg.plant.frictionScale*(f.viscous.*dq+f.coulomb.*tanh(dq/f.smoothingVelocity));
block.Derivatives.Data=[dq;forwardDynamics(p.robot,x(1:6),dq,block.InputPort(1).Data-tauF)];
end
