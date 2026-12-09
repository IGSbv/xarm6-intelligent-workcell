function live_positions(arg)
%LIVE_POSITIONS Ten stored joint poses (pos1..pos10) for the live xArm6 jog model.
%   live_positions()        open a small button panel (POS 1 .. POS 10, HOME, HOLD, MOVE)
%   live_positions(3)       go to pos3 (works from the command line while the model runs)
%   live_positions('home')  return to the initial pose
% Edit the table P below to change the poses. Values are joint targets in DEGREES, one row per
% position, columns J1..J6. Joint envelope (targets outside it are clipped by the model):
%   J1 [-180 180]  J2 [-90 60]  J3 [-120 -10]  J4 [-180 180]  J5 [-60 150]  J6 [-180 180]
% This sets the same Simulink parameters the sliders use, so the sliders follow. The live model
% has NO collision checking: keep poses clear of the table and base yourself.
mdl='xarm6_live_control';
P=[   0 -30  -30    0  45    0;    % pos1  ready
     45 -30  -30    0  45    0;    % pos2  base left
    -45 -30  -30    0  45    0;    % pos3  base right
     90 -20  -50    0  60    0;    % pos4  far left
    -90 -20  -50    0  60    0;    % pos5  far right
     30  10  -60   45  70  -45;    % pos6  reach forward, wrist turned
    -30  10  -60  -45  70   45;    % pos7  mirror of pos6
     60 -45  -90   90  90   90;    % pos8  folded, wrist rolled
    -60 -45  -90  -90  90  -90;    % pos9  mirror of pos8
    120 -10  -40   60  30 -120];   % pos10 wide swing
if nargin==0, openPanel(mdl,P); return; end
if ~bdIsLoaded(mdl), error('live_positions:model','Run start_live_control first so %s is open.',mdl); end
if (ischar(arg)||isstring(arg)) && strcmpi(char(arg),'home')
    set_param([mdl '/Motion_Enable'],'Value','1'); set_param([mdl '/Home_Selected'],'Value','1');
    fprintf('HOME selected\n'); return
end
n=round(arg); if n<1 || n>size(P,1), error('live_positions:index','Position must be 1..%d.',size(P,1)); end
set_param([mdl '/Home_Selected'],'Value','0'); set_param([mdl '/Motion_Enable'],'Value','1');
for j=1:6, set_param(sprintf('%s/Joint_Targets/J%d_deg',mdl,j),'Value',num2str(P(n,j),17)); end
fprintf('pos%d: [%s] deg\n',n,strtrim(sprintf('%g ',P(n,:))));
end

function openPanel(mdl,P)
f=figure('Name','xArm6 stored positions','NumberTitle','off','MenuBar','none','ToolBar','none','Position',[100 100 330 330]);
for n=1:size(P,1)
    r=floor((n-1)/2); c=mod(n-1,2);
    uicontrol(f,'Style','pushbutton','String',sprintf('POS %d',n),'Position',[15+c*155 285-r*48 140 40],'FontSize',11,'Callback',@(~,~)live_positions(n));
end
uicontrol(f,'Style','pushbutton','String','HOME','Position',[15 40 140 40],'FontSize',11,'Callback',@(~,~)live_positions('home'));
uicontrol(f,'Style','pushbutton','String','HOLD','Position',[170 40 65 40],'FontSize',11,'Callback',@(~,~)setSwitch(mdl,'Motion_Enable','0'));
uicontrol(f,'Style','pushbutton','String','MOVE','Position',[240 40 65 40],'FontSize',11,'Callback',@(~,~)setSwitch(mdl,'Motion_Enable','1'));
uicontrol(f,'Style','text','String','Press Run in the model first. Click a position; the sliders follow.','Position',[15 5 300 30],'HorizontalAlignment','left');
end
function setSwitch(mdl,name,v)
if bdIsLoaded(mdl), set_param([mdl '/' name],'Value',v); end
end
