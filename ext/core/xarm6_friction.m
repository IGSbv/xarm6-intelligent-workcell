function f = xarm6_friction(cfg,dq,scale)
%XARM6_FRICTION Same smooth Coulomb+viscous model as plant_sfun/live_plant_sfun.
if nargin<3, scale=1; end
fr=cfg.friction; f=scale*(fr.viscous(:).*dq(:)+fr.coulomb(:).*tanh(dq(:)/fr.smoothingVelocity));
end
