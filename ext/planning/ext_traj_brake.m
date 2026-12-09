function tr = ext_traj_brake(q,dq,amax)
%EXT_TRAJ_BRAKE Smooth stop from reference state (q,dq): v(t)=v0(1-3tau^2+2tau^3).
% Peak deceleration 1.5|v0|/T <= amax on every joint (simulated-reference braking, not an e-stop).
T=max(max(1.5*abs(dq(:))./amax(:)),0.05);
tr.kind='brake'; tr.seg=struct('type','brake','t0',0,'T',T,'qa',q(:),'d',dq(:));
tr.duration=T; tr.wp=[q(:) q(:)+0.5*dq(:)*T]; tr.vmax=[]; tr.amax=amax(:);
end
