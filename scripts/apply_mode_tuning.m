function cfg=apply_mode_tuning(cfg,mode)
if mode<=2 && isfield(cfg,'tunedPID')
    cfg.controller.pidKp=cfg.tunedPID(mode).pidKp;
    cfg.controller.pidKd=cfg.tunedPID(mode).pidKd;
    cfg.controller.pidKi=cfg.tunedPID(mode).pidKi;
end
end
