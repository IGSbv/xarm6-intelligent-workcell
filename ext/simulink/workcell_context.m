function out = workcell_context(action,name,value)
%WORKCELL_CONTEXT Process-local store shared by the workcell S-functions (same pattern as live_context).
% exercised headless in MATLAB R2026a; see ext/docs/VERIFICATION_STATUS.md.
persistent store
if isempty(store), store=struct(); end
switch action
    case 'set', store.(name)=value; out=[];
    case 'get', out=store.(name);
    case 'has', out=isfield(store,name);
    case 'clear', store=struct(); out=[];
    otherwise, error('workcell_context:action','Unknown action');
end
end
