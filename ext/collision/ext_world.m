function w = ext_world(op,w,varargin)
%EXT_WORLD Workcell environment: table, ground plane and movable obstacles (world frame, m).
%   w = ext_world('default')                         table top at z=0, robot base at origin
%   w = ext_world('add_box',w,id,center,half,yaw)    oriented (yaw about z) box obstacle
%   w = ext_world('add_sphere',w,id,center,radius)
%   w = ext_world('move',w,id,center)   w = ext_world('remove',w,id)
%   w = ext_world('activate',w,id,tf)   (inactive obstacles are ignored by all checks)
% Obstacle poses are assumed known (simulated perception, no sensor model).
switch op
    case 'default'
        w.table=struct('center',[0.30;0;-0.025],'half',[0.60;0.50;0.025],'yaw',0);
        w.groundZ=-0.75; w.obstacles=struct('id',{},'type',{},'center',{},'half',{},'radius',{},'yaw',{},'active',{});
    case 'add_box'
        o=struct('id',varargin{1},'type','box','center',varargin{2}(:),'half',varargin{3}(:),'radius',0,'yaw',varargin{4},'active',true);
        w.obstacles(end+1)=o;
    case 'add_sphere'
        o=struct('id',varargin{1},'type','sphere','center',varargin{2}(:),'half',[0;0;0],'radius',varargin{3},'yaw',0,'active',true);
        w.obstacles(end+1)=o;
    case 'move'
        i=find_id(w,varargin{1}); w.obstacles(i).center=varargin{2}(:);
    case 'remove'
        i=find_id(w,varargin{1}); w.obstacles(i)=[];
    case 'activate'
        i=find_id(w,varargin{1}); w.obstacles(i).active=logical(varargin{2});
    otherwise, error('ext_world:op','Unknown op %s',op);
end
end
function i=find_id(w,id)
i=0; for k=1:numel(w.obstacles), if strcmp(w.obstacles(k).id,id), i=k; end, end
assert(i>0,'ext_world:id','Unknown obstacle id %s',id);
end
