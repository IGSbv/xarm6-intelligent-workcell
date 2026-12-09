function S = ext_scenarios(m,cfg)
%EXT_SCENARIOS The seven task families of the extension study (identical worlds, goals and seeds for
% every controller). Each element is a scenario for ext_sim_run plus bookkeeping fields:
% group, planKey (runs sharing a key share ONE plan), expectReject (correct outcome is rejection).
q0=cfg.q0; G1=struct('p',[0.35;0.25;0.25],'R',[]); W0=ext_world('default'); modes=[1 3 4];
pillar=ext_world('add_box',W0,'pillar',[0.47;0.17;0.3],[0.03;0.03;0.3],0);
r0=ext_plan(m,cfg,W0,q0,G1,struct('mass',3,'seed',1)); cands=r0.ik.candidates;
layouts=cell(1,5); layouts{1}=pillar; names={'pillar','rand1','rand2','rand3','rand4'};
nobs=[1 2 2 3 3]; for k=2:5, layouts{k}=ext_random_world(1000+k,nobs(k),cfg,m,q0,cands); end
S=struct('group',{},'name',{},'planKey',{},'expectReject',{},'scn',{});
base=struct('name','','mode',3,'payload',0,'world',W0,'qStart',q0,'goal',G1,'events',[],'seed',1,'tMax',16,'planOpts',struct(),'reactive',true,'settle',1.0);
% S1 no obstacles, zero payload
for mo=modes, S(end+1)=mk('S1','no_obstacles_zero_payload',mo,'S1',false,base,struct('mode',mo)); end %#ok<AGROW>
% S2 static obstacles, zero payload ; S3 static obstacles, unknown payload (explicit list 0.6..2.9 kg)
for L=1:5
    for mo=modes, S(end+1)=mk('S2',['static_' names{L} '_zero_payload'],mo,['S2_' names{L}],false,base,struct('mode',mo,'world',layouts{L})); end %#ok<AGROW>
end
payS3=[0.8 2.6 1.4 2.9 0.6];   % explicit unknown-payload draws in 0.5..3.0 kg (the LCG's first output is nearly linear in the seed)
for L=1:5
    pay=payS3(L);
    for mo=modes, S(end+1)=mk('S3',['static_' names{L} '_unknown_payload'],mo,['S3_' names{L}],false,base,struct('mode',mo,'world',layouts{L},'payload',round(pay*100)/100)); end %#ok<AGROW>
end
% S4 new obstacle during execution: long swing to G4, pillar appears at 0.64 s on the nominal path (perceived 0.1 s
% later), payload 1.5 kg. The nominal path penetrates it by 7.6 cm, so the no-reaction ablation really collides.
G4=struct('p',[0.15;0.38;0.30],'R',[]);
ev=struct('t',0.64,'op','add_box','id','newpillar','center',[0.26;0.31;0.3],'half',[0.03;0.03;0.3],'yaw',0);
for mo=modes, S(end+1)=mk('S4','new_obstacle_during_execution',mo,'S4',false,base,struct('mode',mo,'payload',1.5,'events',ev,'goal',G4,'tMax',40)); end %#ok<AGROW>
S(end+1)=mk('S4','new_obstacle_ABLATION_no_reaction',4,'S4',false,base,struct('mode',4,'payload',1.5,'events',ev,'reactive',false,'goal',G4,'tMax',40)); 
% S5 torque-constrained execution (assumed joint-2 limit lowered to 31.5 N*m), true payload 3 kg
tl=cfg.torqueLimit(:); tl(2)=31.5;
for mo=modes, S(end+1)=mk('S5','torque_constrained_retimed',mo,'S5',false,base,struct('mode',mo,'payload',3,'torqueLimit',tl)); end %#ok<AGROW>
for mo=[3 4], S(end+1)=mk('S5','torque_constrained_ABLATION_no_feasibility_check',mo,'S5skip',false,base,struct('mode',mo,'payload',3,'torqueLimit',tl,'planOpts',struct('skipTorque',true))); end %#ok<AGROW>
% S6 payload variation: constant payload sweep, then an unannounced payload step during motion
for pay=[0.5 1.5 2.5 3.0]
    for mo=modes, S(end+1)=mk('S6',sprintf('payload_%gkg',pay),mo,sprintf('S6_%g',pay),false,base,struct('mode',mo,'payload',pay)); end %#ok<AGROW>
end
step=struct('t',1.0,'op','set_payload','id','','mass',2.5);
for mo=modes, S(end+1)=mk('S6','payload_step_0p5_to_2p5kg_at_1s',mo,'S6_step',false,base,struct('mode',mo,'payload',0.5,'events',step,'settle',3.0)); end %#ok<AGROW>
% S7 goals that must be rejected (no motion)
rej={'unreachable_goal',struct('p',[1.5;0;0.3],'R',[]),struct();
     'goal_below_table',struct('p',[0.3;0.1;-0.15],'R',[]),struct();
     'goal_inside_obstacle',G1,struct('world',ext_world('add_box',W0,'blk',[0.35;0.25;0.25],[0.1;0.1;0.1],0));
     'start_inside_obstacle',G1,struct('world',ext_world('add_box',W0,'ovl',[0.33;0;0.34],[0.2;0.2;0.2],0));
     'static_torque_infeasible_5kg',G1,struct('payload',5,'planOpts',struct('mass',5))};
for k=1:size(rej,1)
    o=rej{k,3}; o.mode=4; o.goal=rej{k,2}; S(end+1)=mk('S7',rej{k,1},4,['S7_' rej{k,1}],true,base,o); %#ok<AGROW>
end
% near-singular orientation request (wrist aligned, q5 = 0)
qs=[0.3;-0.4;-0.8;0.2;0.0;0.1]; T=xarm6_fk(m,qs); o=struct('mode',4,'goal',struct('p',T(1:3,4,6),'R',T(1:3,1:3,6)),'qStart',qs);
S(end+1)=mk('S7','near_singular_orientation_goal',4,'S7_singular',true,base,o);
end
function r=mk(g,nm,mo,key,rej,base,o)
sc=base; fn=fieldnames(o); for i=1:numel(fn), sc.(fn{i})=o.(fn{i}); end
sc.mode=mo; if ~isfield(o,'mode'), sc.mode=mo; end
sc.name=sprintf('%s|%s|mode%d',g,nm,sc.mode);
r=struct('group',g,'name',nm,'planKey',key,'expectReject',rej,'scn',sc);
end
