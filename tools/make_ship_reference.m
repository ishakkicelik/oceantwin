function make_ship_reference(mss, out)
%MAKE_SHIP_REFERENCE Reference data for the ships from the Marine Systems Simulator (MSS).
%   Offshore supply vessel (osv.m, SIMosv.m) and container ship (container.m).
%   Made with the files of MSS of 20 November 2025, because our supply vessel follows osv.m of that time. The newer osv.m
%   has another hull and other equations, and needs other test data. container.m and clarke83.m have not changed.
%   SIMosv.m runs as a copy in a temporary folder, see make_maneuver_reference.m.
addpath(genpath(fullfile(mss,'LIBRARY')),genpath(fullfile(mss,'VESSELS')), ...
    fullfile(mss,'HYDRO'),genpath(fullfile(mss,'INS')),genpath(fullfile(mss,'GNC')));
rng(20261226,'twister'); N=200; u=@(r,c,a)a.*(2*rand(r,c)-1); S=struct; clear osv
S.osv_x=[.5+7*rand(1,N);u(2,N,1);u(1,N,.05);u(1,N,.03);u(1,N,.03);u(2,N,500);u(1,N,1);u(1,N,.2);u(1,N,.1);u(1,N,pi)];
S.osv_u=[u(4,N,140);u(2,N,pi)]; S.osv_V=.4*rand(1,N); S.osv_b=u(1,N,pi); S.osv_dx=zeros(12,N);
S.con_x=[4+5*rand(1,N);u(1,N,1);u(1,N,.01);u(2,N,1000);u(1,N,pi);u(1,N,.02);u(1,N,.2);u(1,N,.17);40+80*rand(1,N)];
S.con_u=[u(1,N,.3);20+130*rand(1,N)]; S.con_dx=zeros(10,N);
for k=1:N
    S.osv_dx(:,k)=osv(S.osv_x(:,k),S.osv_u(:,k),S.osv_V(k),S.osv_b(k));
    S.con_dx(:,k)=container(S.con_x(:,k),S.con_u(:,k));
end
[~,~,S.osv_M]=osv(S.osv_x(:,1),S.osv_u(:,1));
S.clarke_dim=[175 25.4 8.5 .56]; [S.clarke_M,S.clarke_N]=clarke83(7,175,25.4,8.5,.56,40,0);
% Open-loop turns, sampled once per second
h=.02; m=10000; S.traj_t=(0:50:m)*h; S.osv_traj_u=[40;40;90;120;.15;.1];
x=[4;zeros(11,1)]; X=zeros(12,m+1); X(:,1)=x;
for k=1:m, x=rk4(@osv,h,x,S.osv_traj_u,0,0); X(:,k+1)=x; end
S.osv_traj=X(:,1:50:end);
% Dynamic positioning
set(0,'DefaultFigureVisible','off'); tmp=tempname; mkdir(tmp); addpath(tmp);
patch('SIMosv',tmp,'function [t,a]=run_osv()',{'simdata(i, :) = [eta'', nu'', ui''];','simdata(i, :) = [eta'', nu'', ui'']; a(i,:)=[x'' ui''];'});
[~,a]=run_osv(); S=keep(S,'sim_osv',a); rmpath(tmp); rmdir(tmp,'s');
save(out,'-struct','S','-v7'); fprintf('saved %s\n',out);
end

function S=keep(S,name,a)
%KEEP The state once in a second and the commands of every step.
S.([name '_x'])=a(1:20:end,1:12); S.([name '_u'])=a(:,13:end);
end

function patch(name,folder,head,changes)
%PATCH Copy of a SIM file that needs no window and returns its data.
s=strrep(fileread(which(name)),char(13),''); n=regexp(head,'=(\w+)\(','tokens','once');
s=regexprep(s,'^function [^\n]*',head,'once');
for k=1:size(changes,1)
    assert(contains(s,changes{k,1}),'%s: the line "%s" is no longer there',name,changes{k,1}); s=strrep(s,changes{k,1},changes{k,2});
end
s=regexprep(s,'\n(clearvars|close all);[^\n]*',''); s=regexprep(s,'\n%% PLOTS','\nreturn\n%% PLOTS','once');
s=regexprep(s,'\nh_waitbar = [^\n]*',''); s=regexprep(s,'\n *waitbar\(.*?\);',''); s=regexprep(s,'\nclose\(h_waitbar\);[^\n]*','');
f=fopen(fullfile(folder,[n{1} '.m']),'w'); fwrite(f,s); fclose(f); rehash
end
