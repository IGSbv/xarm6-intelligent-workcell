function out = ext_rng(action,arg)
%EXT_RNG Portable seeded generator (Park-Miller LCG, exact in double precision).
% Produces identical streams in MATLAB and Octave. Usage:
%   ext_rng('seed',s); u=ext_rng('uniform',n); z=ext_rng('normal',n);
persistent state
if isempty(state), state=731; end
switch action
    case 'seed', state=mod(floor(abs(arg)),2147483646)+1; out=state;
    case 'uniform'
        out=zeros(arg,1);
        for i=1:arg, state=mod(16807*state,2147483647); out(i)=state/2147483647; end
    case 'normal'
        u=ext_rng('uniform',2*arg); out=sqrt(-2*log(u(1:arg))).*cos(2*pi*u(arg+1:end));
    otherwise, error('ext_rng:action','Unknown action.');
end
end
