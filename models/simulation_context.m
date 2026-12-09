function value = simulation_context(action,key,value)
% Session-local context for normal-mode MATLAB S-functions, not reentrant.
% Controller receives a whitelist context with no plant or true-payload fields.
persistent contexts
if isempty(contexts), contexts=struct; end
switch action
    case 'set', contexts.(key)=value;
    case 'get', value=contexts.(key);
    case 'clear', contexts=struct; value=[];
    otherwise, error('Unknown context action.');
end
end
