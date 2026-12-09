function ext_view(action,varargin)
%EXT_VIEW Live 3-D workcell (not separately verified in MATLAB). Uses only show() options the research live
% viewer already used in R2026a, plus plain plot3/patch/text for the workcell elements.
persistent fig ax robot hTcp hTrail hPlan hGoal hPay hTxt hObs trail
switch action
    case 'start'
        cfg=workcell_context('get','cfg'); robot=load_project_robot(cfg,1,1,1,true);
        if ~isempty(fig) && isgraphics(fig), close(fig); end
        fig=figure('Name','xArm6 intelligent workcell','NumberTitle','off','Color','w','Position',[60 60 980 760]); ax=axes(fig);
        show(robot,cfg.q0,'Parent',ax,'PreservePlot',false,'FastUpdate',true,'DisplayBodyDetails','off','Frames','off','Collisions','off'); hold(ax,'on');
        [X,Y]=meshgrid([-0.3 0.9],[-0.5 0.5]); surf(ax,X,Y,zeros(2),'FaceColor',[0.55 0.4 0.3],'FaceAlpha',0.5,'EdgeColor','none');
        hGoal=plot3(ax,nan,nan,nan,'p','MarkerSize',16,'MarkerFaceColor','y','MarkerEdgeColor','k');
        hPlan=plot3(ax,nan,nan,nan,'--','Color',[0 .45 .74],'LineWidth',1.5); hTrail=plot3(ax,nan,nan,nan,'-','Color',[.85 .33 .1],'LineWidth',2);
        hPay=plot3(ax,nan,nan,nan,'o','MarkerSize',14,'MarkerFaceColor',[1 .6 0],'MarkerEdgeColor','k'); hObs=gobjects(0); trail=zeros(3,0);
        hTxt=text(ax,-0.25,-0.45,0.95,'','FontSize',10,'FontWeight','bold','BackgroundColor','w');
        view(ax,135,24); axis(ax,'equal'); xlim(ax,[-0.3 0.9]); ylim(ax,[-0.5 0.5]); zlim(ax,[-0.05 1]); grid(ax,'on'); title(ax,'xArm6 workcell (simulated)'); drawnow;
    case 'update'
        x=varargin{1}; st=varargin{2}; mhat=varargin{3}; mtrue=varargin{4}; m=workcell_context('get','m'); task=workcell_context('get','task');
        if isempty(fig) || ~isgraphics(fig), return; end
        q=x(1:6); show(robot,q,'Parent',ax,'PreservePlot',false,'FastUpdate',true,'DisplayBodyDetails','off','Frames','off','Collisions','off');
        T=xarm6_fk(m,q); p=T(1:3,4,6); trail(:,end+1)=p; set(hTrail,'XData',trail(1,:),'YData',trail(2,:),'ZData',trail(3,:));
        if mtrue>0, pp=p+T(1:3,1:3,6)*m.payloadCom; set(hPay,'XData',pp(1),'YData',pp(2),'ZData',pp(3)); else, set(hPay,'XData',nan,'YData',nan,'ZData',nan); end
        if ~isempty(task.traj)   % planned TCP path from the task's current reference trajectory
            tt=linspace(0,task.traj.duration,40); P=zeros(3,numel(tt)); for k=1:numel(tt), Tk=xarm6_fk(m,ext_traj_eval(task.traj,tt(k))); P(:,k)=Tk(1:3,4,6); end
            set(hPlan,'XData',P(1,:),'YData',P(2,:),'ZData',P(3,:));
        end
        if ~isempty(task.qGoal), Tg=xarm6_fk(m,task.qGoal); set(hGoal,'XData',Tg(1,4,6),'YData',Tg(2,4,6),'ZData',Tg(3,4,6)); end
        w=workcell_context('get','task').world; delete(hObs); hObs=gobjects(0);
        for k=1:numel(w.obstacles)
            o=w.obstacles(k); if ~o.active, continue; end
            if strcmp(o.type,'box'), hObs(end+1)=draw_box(ax,o); end %#ok<AGROW>
        end
        set(hTxt,'String',sprintf('t=%.2fs  state=%s\nmin clearance %.3f m  track err %.2f deg\npayload est %.2f kg (true %.2f kg)',task.time,task.st,st(2),st(3),mhat,mtrue));
        drawnow limitrate;
    case 'stop'
        if ~isempty(fig) && isgraphics(fig), title(ax,'Simulation stopped'); drawnow; end
end
end
function h=draw_box(ax,o)
c=o.center; s=o.half; cy=cos(o.yaw); sy=sin(o.yaw); R=[cy -sy 0; sy cy 0; 0 0 1];
V=[-1 -1 -1;1 -1 -1;1 1 -1;-1 1 -1;-1 -1 1;1 -1 1;1 1 1;-1 1 1].*repmat(s(:)',8,1); V=(R*V')'+repmat(c(:)',8,1);
F=[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8]; h=patch(ax,'Vertices',V,'Faces',F,'FaceColor',[.8 .1 .1],'FaceAlpha',0.55);
end
