function m = xarm6_payload_convention(m,mode)
%XARM6_PAYLOAD_CONVENTION Select the payload inertia convention (see xarm6_model).
c=m.payloadCom; base=0.001*eye(3); m.payloadInertiaConvention=mode;
switch mode
    case 'as_implemented', m.payloadInertiaPerKg=base-(dot(c,c)*eye(3)-c*c');
    case 'physical',       m.payloadInertiaPerKg=base;
    otherwise, error('xarm6_payload_convention:mode','mode must be as_implemented or physical.');
end
end
