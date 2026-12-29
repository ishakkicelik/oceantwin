function make_mss_reference(mss, out)
%MAKE_MSS_REFERENCE Reference data from the Marine Systems Simulator (MSS).
%   Otter USV, REMUS 100 AUV, wave spectra and wind loads.
%   Made with MSS of 25 December 2026, commit 801cd77.
addpath(genpath(mss));
rng(20261225,'twister'); N=200; u=@(r,c,a)a.*(2*rand(r,c)-1); S=struct;
S.ott_x=[u(1,N,3);u(1,N,1);u(1,N,.3);u(3,N,.5);u(2,N,50);u(1,N,.1);u(2,N,.3);u(1,N,pi)];
S.ott_n=u(2,N,120); S.ott_mp=45*rand(1,N); S.ott_rp=[u(1,N,.5);u(1,N,.2);-.5*rand(1,N)];
S.ott_V=rand(1,N); S.ott_b=u(1,N,pi); S.ott_dx=zeros(12,N);
S.rem_x=[2.5*rand(1,N);u(2,N,.5);u(3,N,.5);u(3,N,50);u(1,N,1);u(1,N,1);u(1,N,pi)];
S.rem_u=[u(2,N,.5);u(1,N,1800)]; S.rem_V=rand(1,N); S.rem_b=u(1,N,pi); S.rem_w=u(1,N,.2);
S.rem_dx=zeros(12,N); S.leg_dx=zeros(12,N);
for k=1:N
    S.ott_dx(:,k)=otter(S.ott_x(:,k),S.ott_n(:,k),S.ott_mp(k),S.ott_rp(:,k),S.ott_V(k),S.ott_b(k));
    S.leg_dx(:,k)=otter_legacy(S.ott_x(:,k),S.ott_n(:,k),S.ott_mp(k),S.ott_rp(:,k),S.ott_V(k),S.ott_b(k));
    S.rem_dx(:,k)=remus100(S.rem_x(:,k),S.rem_u(:,k),S.rem_V(k),S.rem_b(k),S.rem_w(k));
end
[~,~,S.ott_M]=otter(); [~,~,S.leg_M]=otter_legacy(); [~,~,S.rem_M]=remus100(); S.rem_g=gravity(deg2rad(63.446827));
% The tables of the Otter as otter.m uses them
q=load('otter_80kg','vessel'); v=q.vessel; v.powerBased.T_126=[5 .5 1]; v.powerBased.delta_zeta_345=[0 .2 .1];
v=computeManeuveringModel(v,3); S.tab_A=v.powerBased.A_eq; S.tab_B=v.powerBased.B_eq; S.tab_C=v.C(:,:,1); S.tab_cg=v.main.CG(:); S.tab_I=diag(v.MRB(4:6,4:6));
% Open-loop turns without payload and current, sampled once per second
h=.02; m=6000; S.traj_t=(0:50:m)*h;
x=zeros(12,1); X=zeros(12,m+1); X(:,1)=x; S.ott_traj_n=[80;60];
for k=1:m, x=rk4(@otter,h,x,S.ott_traj_n,0,zeros(3,1),0,0); X(:,k+1)=x; end
S.ott_traj=X(:,1:50:end);
x=zeros(12,1); x(9)=10; X=zeros(12,m+1); X(:,1)=x; S.rem_traj_u=[deg2rad(3);deg2rad(-2);1200];
for k=1:m, x=rk4(@remus100,h,x,S.rem_traj_u,0,0,0); X(:,k+1)=x; end
S.rem_traj=X(:,1:50:end);
% Wave spectra
S.wave_w=(.2:.05:4)'; S.wave_hs=[.5 1.5 3 6 9]; S.wave_tp=[4 6 9 12 15];
for i=1:5
    H=S.wave_hs(i); T=S.wave_tp(i);
    S.wave_pm(:,i)=waveSpectrum(5,[H,.71*T],S.wave_w,0);
    S.wave_jonswap(:,i)=waveSpectrum(7,[H,2*pi/T,3.3],S.wave_w,0);
    S.wave_dnv(:,i)=waveSpectrum(7,[H,2*pi/T,0],S.wave_w,0);
    for j=1:5, S.wave_torset(:,i,j)=torsetSpectrum(H,2*pi/S.wave_tp(j),S.wave_w); end
end
% Wind loads of a speed boat (Blendermann 1994)
S.wind_g=linspace(0,pi,37); S.wind_tau=zeros(3,37);
for k=1:37, S.wind_tau(:,k)=blendermann94(S.wind_g(k),10,.3,.6,.25,.1,2,14); end
save(out,'-struct','S','-v7'); fprintf('saved %s\n',out);
end
