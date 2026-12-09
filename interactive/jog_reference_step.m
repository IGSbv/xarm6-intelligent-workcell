function [next,ref] = jog_reference_step(targetDeg,motionEnable,homeMode,state,cfg)
%JOG_REFERENCE_STEP Bounded six-joint jog reference governor (radians, seconds).
% targetDeg is the six-slider command in degrees. motionEnable is MOVE/HOLD;
% homeMode selects cfg.q0 instead of the slider command. HOLD decelerates the
% existing reference velocity, allowing qref to advance smoothly to a stop.
% State is [qref; dqref; last_ddqref] (18x1), and output ref has the same layout.

validateattributes(targetDeg,{'numeric'},{'real','finite','vector','numel',6},mfilename,'targetDeg');
validateattributes(motionEnable,{'numeric','logical'},{'real','finite','scalar'},mfilename,'motionEnable');
validateattributes(homeMode,{'numeric','logical'},{'real','finite','scalar'},mfilename,'homeMode');
validateattributes(state,{'numeric'},{'real','finite','vector','numel',18},mfilename,'state');
required = {'Ts','q0','interactive'};
for k=1:numel(required)
    if ~isfield(cfg,required{k}), error('jog_reference_step:Config','Missing cfg.%s.',required{k}); end
end
ci = cfg.interactive;
fields = {'lower','upper','velocityLimit','accelerationLimit'};
for k=1:numel(fields)
    if ~isfield(ci,fields{k}), error('jog_reference_step:Config','Missing cfg.interactive.%s.',fields{k}); end
end
validateattributes(cfg.Ts,{'numeric'},{'real','finite','scalar','positive'},mfilename,'cfg.Ts');
lo = six(ci.lower,'cfg.interactive.lower');
hi = six(ci.upper,'cfg.interactive.upper');
vmax = six(ci.velocityLimit,'cfg.interactive.velocityLimit');
amax = six(ci.accelerationLimit,'cfg.interactive.accelerationLimit');
qhome = six(cfg.q0,'cfg.q0');
if any(lo>=hi) || any(vmax<=0) || any(amax<=0)
    error('jog_reference_step:Config','Joint bounds must increase and speed/acceleration limits must be positive.');
end
dt = cfg.Ts;
state = double(state(:));
q = state(1:6); dq = state(7:12);
if any(q<lo-1e-9 | q>hi+1e-9)
    error('jog_reference_step:StateBounds','Reference state is outside the configured joint envelope.');
end

target = min(max(double(targetDeg(:))*pi/180,lo),hi);
if logical(homeMode), target = min(max(qhome,lo),hi); end
if ~logical(motionEnable), target = q; end % stop where the deceleration ends
err = target-q;
refK = 1;
if isfield(ci,'refK'), refK=ci.refK; end
validateattributes(refK,{'numeric'},{'real','finite','scalar','positive'},mfilename,'cfg.interactive.refK');
vdes = sign(err).*min([vmax, sqrt(2*amax.*abs(err)), refK*abs(err)],[],2);
a = min(max((vdes-dq)/dt,-amax),amax);
vnext = min(max(dq+a*dt,-vmax),vmax);
qnext = q + 0.5*(dq+vnext)*dt;

% Clamp only numerical excursions at physical bounds; never snap to a target.
below = qnext<lo; above = qnext>hi;
qnext(below)=lo(below); qnext(above)=hi(above);
hit = below | above;
vnext(hit)=0;
accel = (vnext-dq)/dt;
next = [qnext;vnext;accel];
ref = [q;dq;accel];
end

function x = six(x,name)
validateattributes(x,{'numeric'},{'real','finite','vector','numel',6},mfilename,name);
x = double(x(:));
end
