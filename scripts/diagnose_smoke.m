function diagnose_smoke()
cfg=setup_project();
nom.base=load_project_robot(cfg,0); nom.unit=load_project_robot(cfg,1);
fprintf('MASS_MATRIX_DIAG '); disp(diag(massMatrix(nom.base,cfg.q0))');
fprintf('GRAVITY '); disp(gravityTorque(nom.base,cfg.q0)');
build_model(cfg);
cfg.duration=4; cfg.reference.duration=4; cfg.reference.rampDuration=1.5;
for mode=[1 2 3 4]
    tic; d=simulate_case(cfg,mode,nom);
    fprintf('DIAG mode%d wall%.2f maxerr%.5g mhat%.4g sat%g\n',mode,toc,max(abs(d.q-d.qr),[],'all'),d.mhat(end),mean(any(abs(d.rawTorque)>cfg.torqueLimit',2)));
    save(fullfile(cfg.root,'results','data',sprintf('diagnostic_%d.mat',mode)),'d','cfg');
end
save_system('six_dof_control'); close_system('six_dof_control',0);
end
