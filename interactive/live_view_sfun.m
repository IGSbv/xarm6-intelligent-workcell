function live_view_sfun(block)
c=live_context('get','viewer');
block.NumDialogPrms=0; block.NumInputPorts=1; block.NumOutputPorts=0;
block.SetPreCompInpPortInfoToDynamic; block.InputPort(1).Dimensions=12; block.InputPort(1).DirectFeedthrough=true;
block.SampleTimes=[c.interactive.graphicsSampleTime 0];
block.RegBlockMethod('Start',@start); block.RegBlockMethod('Outputs',@outputs); block.RegBlockMethod('Terminate',@terminate);
end
function start(~), c=live_context('get','viewer'); live_plot('start',c); end
function outputs(block)
c=live_context('get','viewer'); x=block.InputPort(1).Data; live_plot('update',c,x(1:6),block.CurrentTime);
end
function terminate(~), c=live_context('get','viewer'); live_plot('stop',c); end
