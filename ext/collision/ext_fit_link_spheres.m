function S = ext_fit_link_spheres(root,outFile,counts)
%EXT_FIT_LINK_SPHERES Conservative sphere covers of the actual collision STL meshes.
% Every mesh vertex and triangle centroid lies inside its assigned sphere, so the union of
% spheres covers the sampled mesh surface. Output rows: [link x y z r] (link 0 = base),
% coordinates in the link frame (m). Deterministic (no random numbers).
if nargin<1, root=ext_root(); end
if nargin<2, outFile=fullfile(root,'ext','data','link_spheres.csv'); end
if nargin<3, counts=[4 3 3 8 5 4 4 2]; end   % base, link1..link5, link6(tool) -> 8 entries incl. link6 visual unused
files={'xarm6/visual/link_base.stl','xarm6/visual/link1.stl','xarm6/visual/link2.stl','xarm6/visual/link3.stl',...
       'xarm6/visual/link4.stl','xarm6/visual/link5.stl','end_tool/collision/end_tool.stl'};
k=[4 3 8 5 4 4 2];
S=zeros(0,5);
for i=1:7
    P=read_stl(fullfile(root,'robot','meshes',files{i}));
    c=farthest_centers(P,k(i));
    for it=1:6   % Lloyd refinement
        a=assign(P,c);
        for j=1:size(c,1), if any(a==j), c(j,:)=mean(P(a==j,:),1); end, end
    end
    a=assign(P,c);
    for j=1:size(c,1)
        Q=P(a==j,:); if isempty(Q), continue; end
        d=sqrt(sum((Q-repmat(c(j,:),size(Q,1),1)).^2,2));
        S(end+1,:)=[i-1 c(j,:) max(d)+1e-6]; %#ok<AGROW>
    end
end
% Coverage proof: each sampled point must lie inside at least one sphere of its link.
for i=1:7
    P=read_stl(fullfile(root,'robot','meshes',files{i})); R=S(S(:,1)==i-1,:);
    inside=false(size(P,1),1);
    for j=1:size(R,1), inside=inside|(sqrt(sum((P-repmat(R(j,2:4),size(P,1),1)).^2,2))<=R(j,5)); end
    assert(all(inside),'Sphere cover failed for link %d',i-1);
end
if ~isempty(outFile)
    fid=fopen(outFile,'w'); fprintf(fid,'%d,%.6f,%.6f,%.6f,%.6f\n',S'); fclose(fid);
end
end
function P=read_stl(f)
fid=fopen(f,'r'); fread(fid,80,'uint8'); n=double(fread(fid,1,'uint32')); raw=fread(fid,[50 n],'uint8=>uint8'); fclose(fid);
v=double(typecast(reshape(raw(13:48,:),1,[]),'single')); V=reshape(v,3,[])'; 
tri=reshape(V',9,[])'; C=[(tri(:,1)+tri(:,4)+tri(:,7))/3,(tri(:,2)+tri(:,5)+tri(:,8))/3,(tri(:,3)+tri(:,6)+tri(:,9))/3];
P=unique(round([V;C]*1e6)/1e6,'rows');
end
function c=farthest_centers(P,k)
[~,i0]=max(sum(P.^2,2)); c=P(i0,:); d=sqrt(sum((P-repmat(c,size(P,1),1)).^2,2));
for j=2:k
    [~,ix]=max(d); c(j,:)=P(ix,:); d=min(d,sqrt(sum((P-repmat(P(ix,:),size(P,1),1)).^2,2)));
end
end
function a=assign(P,c)
D=zeros(size(P,1),size(c,1));
for j=1:size(c,1), D(:,j)=sum((P-repmat(c(j,:),size(P,1),1)).^2,2); end
[~,a]=min(D,[],2);
end
