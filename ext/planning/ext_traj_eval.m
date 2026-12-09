function [q,dq,ddq] = ext_traj_eval(tr,t)
%EXT_TRAJ_EVAL Evaluate a trajectory (clamped outside [0,duration]); analytic derivatives.
n=numel(tr.seg);
if t<=0, k=1; elseif t>=tr.duration, k=n; else
    k=1; for i=n:-1:1, if t>=tr.seg(i).t0, k=i; break; end, end
end
s=tr.seg(k); tau=min(1,max(0,(t-s.t0)/s.T));
switch s.type
    case 'minjerk'
        S=10*tau^3-15*tau^4+6*tau^5; dS=30*tau^2-60*tau^3+30*tau^4; ddS=60*tau-180*tau^2+120*tau^3;
        q=s.qa+S*s.d; dq=dS*s.d/s.T; ddq=ddS*s.d/s.T^2;
    case 'brake'   % v(tau)=v0(1-3tau^2+2tau^3); displacement = 0.5*v0*T (d holds v0)
        V=1-3*tau^2+2*tau^3; dV=-6*tau+6*tau^2; X=tau-tau^3+0.5*tau^4;
        q=s.qa+s.d*s.T*X; dq=s.d*V; ddq=s.d*dV/s.T;
    otherwise, error('ext_traj_eval:type','Unknown segment type.');
end
if t>tr.duration, dq=zeros(6,1); ddq=zeros(6,1); end
end
