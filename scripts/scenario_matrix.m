function scenarios=scenario_matrix(base,robot)
% Held-out trajectory evaluation. Training and evaluation payloads may overlap.
base.reference.id='heldout_joint_v2';
base.reference.amplitude=[0.18;0.17;0.16;0.24;0.15;0.20];
base.reference.omega=[0.78;0.92;0.68;0.81;0.66;0.94];
base.reference.phase=[1.1;0.35;0.70;0.10;0.95;0.45];
base.reference.rampDuration=2;
names={'nominal_no_payload','payload_0p5kg','payload_2kg','payload_4kg',...
    'wrong_nominal_payload','disturbance_pulse','reduced_torque_limits',...
    'noisy_sensors','plant_parameter_mismatch','cartesian_circle'};
masses=[0 0.5 2 4 2 2 2 2 2 2];
scenarios=repmat(struct('name','','cfg',base),1,numel(names));
for k=1:numel(names)
    c=base; c.plant.payloadMass=masses(k);
    if k==5, c.controller.nominalPayload=1; c.estimator.initialMass=1; end
    if k==6, c.disturbance.amplitude=[0;3;-2;0.5;0;0]; end
    if k==7
        c.torqueLimit=[12;18;20;3;5;2];
        c.disturbance.amplitude=[0;0;8;0;0;0]; % bounded load pulse forces clipping, then recovery
    end
    if k==8
        c.sensor.encoderNoiseStd=1e-4; c.sensor.velocityNoiseStd=0.002;
        c.sensor.torqueNoiseStd=0.05;
    end
    if k==9
        c.plant.massScale=1.05; c.plant.inertiaScale=1.05; c.plant.frictionScale=1.15;
    end
    if k==10
        c.reference.cartesianRadius=0.025;
        [c,ikReport]=make_cartesian_reference(robot,c);
        save(fullfile(base.root,'results','data','cartesian_reference.mat'),'ikReport','c');
    end
    validate_reference(c,robot);
    scenarios(k).name=names{k}; scenarios(k).cfg=c;
end
end
