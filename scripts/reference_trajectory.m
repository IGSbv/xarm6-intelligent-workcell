function ref = reference_trajectory(t,cfg)
%REFERENCE_TRAJECTORY Smooth six-joint reference and analytic derivatives.
% Output is [q; qdot; qddot] in rad, rad/s, rad/s^2 (18-by-1).
% Joint mode uses a sinusoid with a quintic fade-in/fade-out envelope. The
% envelope is identically one except during configured ramp windows. This
% avoids position/velocity discontinuities at the experiment boundaries.
% Cartesian mode interpolates a precomputed IK path and its derivatives.

r = cfg.reference;
t = min(max(double(t),0),r.duration);
if isfield(r,'kind') && strcmpi(r.kind,'cartesian')
    if isfield(r,'ppQ') && isfield(r,'ppDq') && isfield(r,'ppDdq')
        q=zeros(6,1); dq=q; ddq=q;
        for j=1:6
            q(j)=ppval(r.ppQ{j},t);
            dq(j)=ppval(r.ppDq{j},t);
            ddq(j)=ppval(r.ppDdq{j},t);
        end
    else
        tq = r.time(:);
        q = interp1(tq,r.q,t,'pchip')';
        dq = interp1(tq,r.dq,t,'pchip')';
        ddq = interp1(tq,r.ddq,t,'pchip')';
    end
    ref = [q;dq;ddq];
    return
end

q0 = r.q0(:);
amp = r.amplitude(:);
if isscalar(amp), amp = repmat(amp,6,1); end
omega = r.omega(:);
if isscalar(omega), omega = repmat(omega,6,1); end
phase = r.phase(:);
if isscalar(phase), phase = repmat(phase,6,1); end
if numel(q0)~=6 || numel(amp)~=6 || numel(omega)~=6 || numel(phase)~=6
    error('reference_trajectory:Dimension','q0, amplitude, omega, and phase must each be scalar or six-vectors.');
end

% Quintic smoothstep ramp, differentiated analytically.
if isfield(r,'rampDuration')
    ramp = r.rampDuration;
else
    ramp = min(0.5,r.duration/10);
end
if ramp > 0
    [s,sd,sdd] = smoothEnvelope(t,r.duration,ramp);
else
    s=1; sd=0; sdd=0;
end
theta = omega.*t+phase;
z = sin(theta);
zd = omega.*cos(theta);
zdd = -(omega.^2).*z;
q = q0 + amp.*s.*z;
dq = amp.*(sd.*z+s.*zd);
ddq = amp.*(sdd.*z+2*sd.*zd+s.*zdd);
ref = [q;dq;ddq];
end

function [s,sd,sdd] = smoothEnvelope(t,T,tr)
% Product of quintic rise and fall functions; derivatives use product rule.
[a,ad,add] = smoothStep(min(max(t/tr,0),1),tr);
[b,bd,bdd] = smoothStep(min(max((T-t)/tr,0),1),tr);
bd = -bd; % reversed time argument for the falling edge
s=a*b;
sd=ad*b+a*bd;
sdd=add*b+2*ad*bd+a*bdd;
end

function [y,yd,ydd] = smoothStep(x,scale)
y = 6*x^5-15*x^4+10*x^3;
yd = (30*x^4-60*x^3+30*x^2)/scale;
ydd = (120*x^3-180*x^2+60*x)/scale^2;
if x<=0, y=0; yd=0; ydd=0; end
if x>=1, y=1; yd=0; ydd=0; end
end
