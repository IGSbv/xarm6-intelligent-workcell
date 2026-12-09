function live_plot(action,cfg,q,t)
% Low-rate graphics driven by the Simulink plant signal, not prerecorded data.
persistent robot fig ax
switch action
    case 'start'
        if ~cfg.interactive.visualize, return; end
        robot=load_project_robot(cfg,cfg.plant.payloadMass,1,1,true);
        if ~isempty(fig) && isgraphics(fig), close(fig); end
        fig=figure('Name','xArm6 live — Simulink plant','NumberTitle','off','Color','w','Position',[70 70 900 720]);
        ax=axes(fig); show(robot,cfg.q0,'Parent',ax,'PreservePlot',false,'FastUpdate',true,...
            'DisplayBodyDetails','off','Frames','off','Collisions','off');
        view(ax,135,25); axis(ax,'equal'); xlim(ax,[-.8 .8]); ylim(ax,[-.8 .8]); zlim(ax,[-.1 1.1]);
        title(ax,'Live xArm6 — move the six Simulink sliders'); drawnow;
    case 'update'
        if cfg.interactive.visualize && ~isempty(fig) && isgraphics(fig)
            show(robot,q,'Parent',ax,'PreservePlot',false,'FastUpdate',true,...
                'DisplayBodyDetails','off','Frames','off','Collisions','off');
            title(ax,sprintf('Live xArm6 | t = %.2f s | commands: Simulink dashboard',t));
        end
        drawnow limitrate; % also services live controls/timers without graphics
    case 'stop'
        if ~isempty(fig) && isgraphics(fig), title(ax,'Simulation stopped — press Run in Simulink to restart'); drawnow; end
end
end
