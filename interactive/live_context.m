function value=live_context(action,key,value)
% Independent of the research simulation context; one live model per process.
persistent contexts
if isempty(contexts), contexts=struct; end
switch action
    case 'set', contexts.(key)=value;
    case 'get', value=contexts.(key);
    case 'clear', contexts=struct; value=[];
    otherwise, error('Unknown live context action.');
end
end
