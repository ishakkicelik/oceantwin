function make_maneuver_reference(mss, out)
%MAKE_MANEUVER_REFERENCE The tests of the Marine Systems Simulator (MSS) for the vehicles that we also have.
%   Container ship: turncircle.m, zigzag.m and pullout.m with the settings of exTurnCircle.m, exZigZag.m and exPullout.m,
%     a rudder step as in exKT.m, and SIMcontainer.m. The first three take steps of 0.1 s with the method of Euler, so the
%     turn and the zigzag run a second time with 0.005 s, and the turn a third time with rk4.m, which also gives the roll.
%   Otter: SIMotter.m with heading steps and with waypoints (the ways 1 and 2), without waves. REMUS 100:
%     SIMremus100.m with steps of heading and depth and with waypoints (1 and 3), and zigzag6dof.m as in exZigZag.m.
%   The SIM files run as a copy in a temporary folder. Only the dialog boxes and the drawing are taken out and the commands
%   for the propellers and rudders are kept. The files of MSS stay as they are.
%
%   matlab -batch "addpath tools; make_maneuver_reference('../MSS-master','maneuvers.mat')"
%   python tools/mat_to_npz.py maneuvers.mat oceantwin_core/test/data/maneuvers.npz
%   Made with MSS of 25 December 2026, commit 801cd77.
addpath(genpath(mss));
set(0,'DefaultFigureVisible','off'); S=struct; d=pi/180;
x0=[8 0 0 0 0 0 0 0 0 70]'; every=@(h)round(1/h);
for c={{'fossen',.1},{'fine',.005}}
    h=c{1}{2}; k=every(h);
    [t,u,v,r,x,y,psi,U]=turncircle('container',x0,[-35*d,80],700,100,h); a=[t,u,v,r,x,y,psi,U]; S.(['turn_' c{1}{1}])=a(1:k:end,:);
    [t,u,v,r,x,y,psi,U]=zigzag('container',x0,[0,80],600,10,h,[20,10]); a=[t,u,v,r,x,y,psi,U]; S.(['zigzag_' c{1}{1}])=a(1:k:end,:);
end
% The same turn with rk4.m, all ten states
h=.02; x=x0; n=round(700/h); X=zeros(10,n+1); X(:,1)=x;
for k=1:n, u=[-35*d*(round((k-1)*h)>=100);80]; x=rk4(@container,h,x,u); X(:,k+1)=x; end
S.turn_states=X(:,1:50:end);
% Pull-out and rudder step
[~,~,~]=pullout('container',x0,[20*d,80],.1);
P=zeros(2,1201); for q=1:2
    x=x0; h=.02; for k=0:60000, if mod(k,50)==0, P(q,k/50+1)=x(3); end, x=rk4(@container,h,x,[(3-2*q)*20*d*(round(k*h)<600);80]); end
end
S.pullout=P;
x=x0; R=zeros(10,201); for k=0:10000, if mod(k,50)==0, R(:,k/50+1)=x; end, x=rk4(@container,h,x,[5*d;80]); end
S.step=R;
% SIM files
rng(20261227,'twister'); tmp=tempname; mkdir(tmp); addpath(tmp);
patch('SIMcontainer',tmp,'function [t,a]=run_container()',{'simdata1(i,:) = x1'';','simdata1(i,:) = x1''; a(i,:)=[x1'' delta_c n_c];'});
[~,a]=run_container(); S.sim_container=a(1:10:end,:);
calm=struct('wavesEnabled',false,'Hs',0,'w0',1,'beta_wave',0,'Vc',.3,'betaVc',30*d);
patch('SIMotter',tmp,'function [t,a]=run_otter(cfg)',{'cfg = guiSIMotter();','';'simdata(i, :) = [x'',','a(i,:)=[x'' n'']; simdata(i, :) = [x'','});
for c=1:2, [~,a]=run_otter(struct('simulation',struct('h',.05,'T_final',1000),'environment',calm,'controlFlag',c,'useLegacy',false)); S=keep(S,sprintf('sim_otter_%d',c),a); end
patch('SIMremus100',tmp,'function [t,a]=run_remus(ControlFlag,KinematicsFlag,environment,current)',{'[ControlFlag, KinematicsFlag, environment, current] = controlMethod();','';'simData(i,:) = [z_d theta_d psi_d r_d Vc betaVc vD_c ui'' x''];','simData(i,:) = [z_d theta_d psi_d r_d Vc betaVc vD_c ui'' x'']; a(i,:)=[x'' ui'' Vc betaVc vD_c];'});
for c=[1 3], [~,a]=run_remus(c,1,calm,struct('Vc',.5,'betaVc',30*d,'gammaVc',atan2(.1,.5),'model','stochastic')); S=keep(S,sprintf('sim_remus_%d',c),a); end
% exZigZag.m for the REMUS 100 with the rules of zigzag6dof.m, which returns nothing
h=.02; clear remus100; x=zeros(12,1); n=round(100/h); a=zeros(n+1,15); u=[0;0;300];
for k=1:n+1
    time=(k-1)*h; if round(time)==10, u(1)=20*d; end
    if round(time)>10, if x(12)>=20*d && x(6)>0, u(1)=-20*d; elseif x(12)<=-20*d && x(6)<0, u(1)=20*d; end, end
    a(k,:)=[x' u']; x=rk4(@remus100,h,x,u);
end
S.zigzag_remus_x=a(1:50:end,1:12); S.zigzag_remus_u=a(:,13:15);
rmpath(tmp); rmdir(tmp,'s');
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
