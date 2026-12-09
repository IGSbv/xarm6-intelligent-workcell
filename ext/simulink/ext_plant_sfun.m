function ext_plant_sfun(block)
% Continuous plant with a payload-mass INPUT (ground truth from the dashboard; controllers never see it).
% Uses exact mass-affinity of the rigid-body equations (validated for inverseDynamics in the research study):
% M(m)=M0+m(M1-M0), h(m)=h0+m(h1-h0). exercised headless in MATLAB R2026a.
block.NumDialogPrms=0; block.NumInputPorts=2; block.NumOutputPorts=1;
block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions=6; block.InputPort(2).Dimensions=1;
for k=1:2, block.InputPort(k).DirectFeedthrough=false; end
block.OutputPort(1).Dimensions=12; block.NumContStates=12; block.SampleTimes=[0 0];
block.RegBlockMethod('InitializeConditions',@initial); block.RegBlockMethod('Outputs',@outputs); block.RegBlockMethod('Derivatives',@derivatives);
end
function initial(block), p=workcell_context('get','plant'); block.ContStates.Data=[p.q0;zeros(6,1)]; end
function outputs(block), block.OutputPort(1).Data=block.ContStates.Data; end
function derivatives(block)
p=workcell_context('get','plant'); x=block.ContStates.Data; q=x(1:6); dq=x(7:12); mp=max(0,block.InputPort(2).Data); f=p.cfg.friction;
tauF=p.cfg.plant.frictionScale*(f.viscous.*dq+f.coulomb.*tanh(dq/f.smoothingVelocity));
M0=massMatrix(p.base,q); M1=massMatrix(p.unit,q); M=M0+mp*(M1-M0);
h0=inverseDynamics(p.base,q,dq,zeros(6,1)); h1=inverseDynamics(p.unit,q,dq,zeros(6,1)); h=h0+mp*(h1-h0);
block.Derivatives.Data=[dq; M\(block.InputPort(1).Data-tauF-h)];
end
