function plant_sfun(block)
% Continuous rigidBodyTree plant integrated by the Simulink solver.
block.NumDialogPrms=0;
block.NumInputPorts=2; block.NumOutputPorts=1;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
for k=1:2
    block.InputPort(k).Dimensions=6;
    block.InputPort(k).DirectFeedthrough=false;
end
block.OutputPort(1).Dimensions=12;
block.NumContStates=12;
block.SampleTimes=[0 0];
block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('InitializeConditions',@initialize);
block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Derivatives',@derivatives);
end
function initialize(block)
p=simulation_context('get','plant');
block.ContStates.Data=[p.q0;zeros(6,1)];
end
function outputs(block)
block.OutputPort(1).Data=block.ContStates.Data;
end
function derivatives(block)
p=simulation_context('get','plant');
x=block.ContStates.Data; q=x(1:6); dq=x(7:12);
f=p.frictionScale*(p.friction.viscous.*dq+p.friction.coulomb.*tanh(dq/p.friction.smoothingVelocity));
ddq=forwardDynamics(p.robot,q,dq,block.InputPort(1).Data+block.InputPort(2).Data-f);
block.Derivatives.Data=[dq;ddq];
end
