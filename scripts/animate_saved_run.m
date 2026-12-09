function animate_saved_run(root)
% Replay saved Simulink coordinates using original licensed visual meshes.
if nargin<1, root=fileparts(fileparts(mfilename('fullpath'))); end
S=load(fullfile(root,'results','data','all_runs.mat'),'runs');
ix=find(strcmp({S.runs.scenario},'cartesian_circle') & strcmp({S.runs.controller},'Estimated_payload_CTC'),1);
run=S.runs(ix); run.cfg.root=root; robot=load_project_robot(run.cfg,run.cfg.plant.payloadMass,1,1,true);
d=run.data; f=figure('Visible','off','Color','w','Position',[100 100 900 700]);
ax=axes(f); show(robot,d.q(1,:)','Parent',ax,'PreservePlot',false,'Visuals','on','Collisions','off','Frames','off');
view(ax,135,25); axis(ax,'equal'); xlim(ax,[-.7 .7]); ylim(ax,[-.7 .7]); zlim(ax,[0 1.2]);
writer=VideoWriter(fullfile(root,'results','figures','xarm6_cartesian_tracking.mp4'),'MPEG-4');
writer.FrameRate=10; open(writer); cleanup=onCleanup(@()close(writer));
frames=round(linspace(1,numel(d.t),121));
for k=frames
    show(robot,d.q(k,:)','Parent',ax,'PreservePlot',false,'FastUpdate',true,'Visuals','on','Collisions','off','Frames','off');
    title(ax,sprintf('xArm6 | estimated payload CTC | t = %.2f s',d.t(k)));
    drawnow; writeVideo(writer,getframe(f));
end
exportgraphics(f,fullfile(root,'results','figures','robot_pose.png'),'Resolution',160);
close(f); clear cleanup;
end
