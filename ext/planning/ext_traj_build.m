function tr = ext_traj_build(wp,vmax,amax,slow)
%EXT_TRAJ_BUILD Time-parameterise a piecewise-linear joint path with min-jerk segments.
% Each straight segment (stop at every waypoint) uses s(tau)=10tau^3-15tau^4+6tau^5, whose peaks
% are max|ds/dtau|=1.875 and max|d2s/dtau2|=5.7735, so with duration T the joint peaks are
% 1.875|dq|/T and 5.7735|dq|/T^2. T is the smallest value meeting vmax/amax on every joint, so
% limits hold analytically; slow>=1 stretches time (speed 1/slow, acceleration 1/slow^2).
if nargin<4, slow=1; end
K=size(wp,2); tr.kind='path'; tr.seg=struct('type',{},'t0',{},'T',{},'qa',{},'d',{}); t=0;
for k=1:K-1
    d=wp(:,k+1)-wp(:,k); T=0;
    T=max([T; 1.875*abs(d)./vmax(:); sqrt(5.7735*abs(d)./amax(:))]); T=max(T,1e-3)*slow;
    tr.seg(k)=struct('type','minjerk','t0',t,'T',T,'qa',wp(:,k),'d',d); t=t+T;
end
tr.duration=t; tr.wp=wp; tr.vmax=vmax(:); tr.amax=amax(:);
end
