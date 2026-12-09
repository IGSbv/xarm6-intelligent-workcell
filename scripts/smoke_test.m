function smoke_test()
cfg=setup_project();
diary(fullfile(cfg.root,'results','logs','smoke_test.txt'));
validate_robot(cfg);
build_model(cfg);
nom.base=load_project_robot(cfg,0); nom.unit=load_project_robot(cfg,1);
validate_reference(cfg,nom.base);
cfg.duration=2; cfg.reference.duration=2;
prepare_simulation(cfg,4,nom);
open_system('six_dof_control');
set_param('six_dof_control','SimulationCommand','update');
tic; data=simulate_case(cfg,4,nom); elapsed=toc;
save(fullfile(cfg.root,'results','data','smoke_test.mat'),'data','cfg','elapsed');
fprintf('SMOKE_TEST_PASSED: %.3fs wall, %d samples, max error %.5f rad\n',elapsed,numel(data.t),max(abs(data.q-data.qr),[],'all'));
diary off;
close_system('six_dof_control',0);
end
