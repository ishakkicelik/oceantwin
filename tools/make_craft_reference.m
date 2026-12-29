function make_craft_reference(mss, out, part)
%MAKE_CRAFT_REFERENCE Reference data for the vehicles that came into the Marine Systems Simulator (MSS) in autumn 2026.
%   Both BlueROV2 models, LAUV Marie, the survey USV with its gyrostabilizer, the Skywalker X8, Northern Clipper and Eelume.
%   Made with MSS of 25 December 2026, commit 801cd77. part: 'craft' or 'snake', they can run at the same time.
addpath(genpath(mss)); rng(20261228,'twister'); warning('off','all');
if nargin < 3 || strcmp(part,'craft'), S = craft(); else, S = snake(); end
save(out,'-struct','S','-v7'); fprintf('saved %s\n',out);
end

function S = craft()
N=200; u=@(r,c,a)a.*(2*rand(r,c)-1); S=struct; h=.02;
% The two BlueROV2 models and LAUV Marie: [u v w p q r north east down phi theta psi], external load, current
names={'rov','heavy','lauv'}; models={@blueROV2,@blueROV2Heavy,@lauvMarie};
for i=1:3
    f=models{i}; n=names{i};
    x=[u(3,N,1.5);u(3,N,1);u(3,N,20);u(1,N,pi);u(1,N,1.3);u(1,N,pi)]; tau=[u(3,N,60);u(3,N,8)];
    V=.6*rand(1,N); b=u(1,N,pi); w=u(1,N,.2); dx=zeros(12,N);
    for k=1:N, dx(:,k)=f(x(:,k),tau(:,k),V(k),b(k),w(k),1); end
    [~,v]=f(zeros(12,1),zeros(6,1),0,0,0,1);
    S.([n '_x'])=x; S.([n '_tau'])=tau; S.([n '_V'])=V; S.([n '_b'])=b; S.([n '_w'])=w; S.([n '_dx'])=dx;
    S.([n '_MA'])=v.MA; S.([n '_D'])=v.D; S.([n '_size'])=[v.main.Lpp v.main.B v.main.T];
    S.([n '_k'])=[v.main.k44 v.main.k55 v.main.k66]; S.([n '_m'])=v.main.m; S.([n '_nabla'])=v.main.nabla;
    S.([n '_CG'])=v.main.CG; S.([n '_CB'])=v.main.CB;
    % 120 s with a constant load in a current
    if i<3, load_=[12;5;3;.1;.05;.4]; else, load_=[14;0;.4;.02;.15;.6]; end
    x=zeros(12,1); x(9)=10; X=zeros(12,6001); X(:,1)=x;
    for k=1:6000, x=rk4(f,h,x,load_,.3,.7,.02,1); X(:,k+1)=x; end
    S.([n '_run'])=X(:,1:50:end); S.([n '_load'])=load_;
end
[~,~,S.rov_B]=blueROV2(zeros(12,1),zeros(6,1),0,0,0,1); [~,~,S.heavy_B]=blueROV2Heavy(zeros(12,1),zeros(6,1),0,0,0,1);
% The survey USV with the numbers of SIMsurveyUSV.m, at the center of gravity
d=load(resolveHydroVesselFile('surveyUSV.mat'),'vessel'); v=d.vessel;
v=computeManeuveringModel(v,3.4,v.powerBased.T_126,v.powerBased.delta_zeta_345,0);
g=struct('K_g',.5*60*sum([.12 .24].^2)*8000*2*pi/60,'I_g',5,'G_g',80,'B_g',16,'D_g',4,'K_coulomb',0,'delta',0,'alpha_max',deg2rad(60),'tau_max',300);
b=v.D(4,4); g.k=2*.25*sqrt(v.M(4,4)*v.G(4,4))-b; g.lambda=.6; g.K_v=1.5*g.K_g^2*(b+g.k)/(4*b*g.k); g.enabled=true;
S.usv_x=[u(3,N,1);u(3,N,.4);u(2,N,20);u(1,N,.3);u(2,N,.3);u(1,N,pi);u(1,N,1);u(1,N,1)]; S.usv_tau=[u(3,N,2e3);u(3,N,2e3)];
S.usv_dx=zeros(14,N); S.usv_torque=zeros(2,N); S.usv_off=zeros(14,N); o=g; o.enabled=false;
for k=1:N
    [S.usv_dx(:,k),c,p]=surveyUSV(S.usv_x(:,k),S.usv_tau(:,k),v,g); S.usv_torque(:,k)=[c;p]; S.usv_off(:,k)=surveyUSV(S.usv_x(:,k),S.usv_tau(:,k),v,o);
end
S.usv_MRB=v.MRB; S.usv_MA=v.MA; S.usv_D=v.D; S.usv_G=v.G; S.usv_size=[v.main.Lpp v.main.B v.main.T]; S.usv_m=v.main.m; S.usv_CG=v.main.CG;
S.usv_quad=v.powerBased.nonlinear_456; S.usv_gm=[v.main.GM_T v.main.GM_L]; S.usv_gyro=[g.K_g g.k g.lambda g.K_v];
for i=1:2   % free roll from 8 degrees without and with the gyro
    q=g; q.enabled=i==2; x=zeros(14,1); x(10)=deg2rad(8); X=zeros(14,4001); X(:,1)=x;
    for k=1:4000, x=rk4(@surveyUSV,.005,x,zeros(6,1),v,q); X(:,k+1)=x; end
    S.(sprintf('usv_roll%d',i-1))=X(:,1:20:end);
end
% Skywalker X8: random flight and the run of SIMskywalkerX8.m
q=u(4,N,.3)+[1;0;0;0]; q=q./vecnorm(q); P=skywalkerX8();
S.x8_x=[18+u(1,N,5);u(1,N,2);1.5+u(1,N,2);u(3,N,.8);u(3,N,100);q;400*rand(1,N)]; S.x8_u=[u(2,N,.4);rand(1,N)]; S.x8_w=[u(2,N,6);u(1,N,1)]; S.x8_dx=zeros(14,N); S.x8_air=zeros(5,N);
for k=1:N, [S.x8_dx(:,k),a]=skywalkerX8(S.x8_x(:,k),S.x8_u(:,k),S.x8_w(:,k),P); S.x8_air(:,k)=[a.airspeed;a.alpha;a.beta;a.thrust;a.propellerTorque]; end
r=SIMskywalkerX8(90,false); i=1:50:numel(r.time);
S.x8_t=r.time(i); S.x8_state=r.state(i,:); S.x8_input=r.input(i,:); S.x8_cross=r.crossTrackError(i); S.x8_trim=[r.trim.state;r.trim.input];
% Northern Clipper
S.clip_x=[u(2,N,50);u(1,N,pi);u(2,N,2);u(1,N,.02)]; S.clip_tau=[u(2,N,4e5);u(1,N,1e7)]; S.clip_dx=zeros(6,N);
for k=1:N, S.clip_dx(:,k)=northernClipper(S.clip_x(:,k),S.clip_tau(:,k)); end
[~,~,S.clip_M,S.clip_D]=northernClipper();
end

function S = snake()
N=100; u=@(r,c,a)a.*(2*rand(r,c)-1); kc=eelume();
q=u(4,N,1); q=q./vecnorm(q);
S.x=[u(3,N,1);u(3,N,.5);u(8,N,.6);u(3,N,10);q;u(8,N,1.2)]; S.u=[u(8,N,25);u(12,N,60)]; S.V=.5*rand(1,N); S.b=u(1,N,pi); S.w=u(1,N,.1);
S.dx=zeros(29,N); S.applied=zeros(20,N); S.B=zeros(14,12,N); S.pos=zeros(3,9,N);
for k=1:N
    [S.dx(:,k),S.applied(:,k)]=eelume(S.x(:,k),S.u(:,k),kc,S.V(k),S.b(k),S.w(k));
    S.B(:,:,k)=eelumeThrusterMatrix(S.x(22:29,k),kc); S.pos(:,:,k)=eelumeLinkPoses(S.x(15:17,k),S.x(18:21,k),S.x(22:29,k),kc);
end
r=SIMeelume(120,false,false); i=1:200:numel(r.time);
S.t=r.time(i); S.state=r.state(i,:); S.input=r.appliedInput(i,:); S.wanted=r.jointReference(i,:); S.place=r.positionReference(i,:);
end
