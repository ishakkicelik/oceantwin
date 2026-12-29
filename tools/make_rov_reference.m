function make_rov_reference(study, mss, out)
%MAKE_ROV_REFERENCE Reference data from the Simulink model of the BlueROV2 Heavy.
%   study : folder with the Simulink study (main_study or sensitivity_study/benzon)
%   mss   : folder of the Marine Systems Simulator
%   out   : output MAT-file
% See also make_mss_reference, mat_to_npz.py
addpath(genpath(mss));
cd(study); setup_review;
rng(20261225,'twister'); N=200; u=@(r,c,a)a.*(2*rand(r,c)-1);
S=struct;

% ROV plant, controller terms, feedforward, thruster map
P=authorsurvey.parameters; G=authorsurvey.geometry; T=load('T200_16V.mat');
S.rov_K=G.K; S.t200=T.T200;
S.rov_x=[u(3,N,1);u(3,N,.8);u(3,N,5);u(2,N,1.2);u(1,N,pi)]; S.rov_tau=u(6,N,40);
S.rov_v=u(3,N,.5); S.rov_scales=.9+.2*rand(18,N);
S.rov_dx=zeros(12,N); S.rov_acc=zeros(6,N); S.rov_fluid=zeros(6,N);
S.ctl_r=[u(3,N,3);u(2,N,.4);u(1,N,pi)]; S.ctl_rd=u(6,N,.3); S.ctl_rdd=u(6,N,.1);
S.ctl_af=u(6,N,.5); S.ctl_z=u(6,N,.5); S.ctl_mode=randi(3,1,N);
S.ctl_tau=zeros(6,N); S.ctl_ff=zeros(6,N); S.ctl_ad=zeros(6,N);
S.mot_req=u(8,N,55); S.mot_pwm=zeros(8,N); S.mot_force=zeros(8,N); S.mot_watt=zeros(8,N);
for k=1:N
    x=S.rov_x(:,k);
    [S.rov_dx(:,k),S.rov_acc(:,k)]=mssstudy.plant_terms(x,S.rov_tau(:,k),S.rov_v(:,k),S.rov_scales(:,k));
    R=authorsurvey.rotation(x(10:12)); s=S.rov_scales(1:6,k);
    S.rov_fluid(:,k)=P.MA*diag(s)*[-cross(x(4:6),R'*S.rov_v(:,k));zeros(3,1)];
    S.ctl_tau(:,k)=mssstudy.control_terms(S.ctl_r(:,k),S.ctl_rd(:,k),x,S.ctl_af(:,k),S.ctl_z(:,k),S.ctl_mode(k),1);
    [S.ctl_ff(:,k),S.ctl_ad(:,k)]=authorsurvey.reference_wrench(S.ctl_r(:,k),S.ctl_rd(:,k),S.ctl_rdd(:,k),x);
    [S.mot_pwm(:,k),S.mot_force(:,k),~,S.mot_watt(:,k)]=authorsurvey.motor(S.mot_req(:,k),T.T200);
end

% EKF sequence
E=authorsurvey.Estimator; M=120; S.ekf_z=zeros(12,M); S.ekf_tau=u(6,M,5); S.ekf_v=repmat([.18;.18;0],1,M);
S.ekf_x=zeros(12,M); xt=[zeros(6,1);0;0;2;0;0;0];
for k=1:M
    xt=xt+.05*[u(6,1,.2);u(3,1,.2);u(3,1,.2)]; S.ekf_z(:,k)=xt+.03*randn(12,1);
    S.ekf_x(:,k)=step(E,S.ekf_z(:,k),S.ekf_tau(:,k),S.ekf_v(:,k));
end

% Reference trajectories
S.ref_t=0:.37:179.9; n=numel(S.ref_t); S.ref_r=zeros(6,n,4); S.ref_rd=S.ref_r; S.ref_rdd=S.ref_r;
for q=1:4, for k=1:n
    [S.ref_r(:,k,q),S.ref_rd(:,k,q),S.ref_rdd(:,k,q)]=motionstudy.reference(S.ref_t(k),q);
end, end

% Closed loop in Simulink with both noise sources off
c=0;
for route=[1 4], for mode=1:3
    c=c+1; in=noise_free(mode,20201,route,1); o=sim(in);
    assert(isempty(o.ErrorMessage),o.ErrorMessage);
    if route==4, Tend=180; else, Tend=120; end
    R=mssstudy.extract(o,Tend); ix=1:25:numel(R.t);
    S.(sprintf('sim_r%d_m%d',route,mode))=struct('t',R.t(ix),'state',R.state(ix,:),'reference',R.reference(ix,:));
    fprintf('closed loop route %d mode %d done\n',route,mode);
end, end
C=authorsurvey.scenario(20201); S.sim_scales=C.scales; S.sim_names=fieldnames(R);

save(out,'-struct','S','-v7'); fprintf('saved %s\n',out);
end
function in=noise_free(mode,seed,route,condition)
in=motionstudy.input(mode,seed,route,condition);mdl='BlueROV2MotionReview';
in=in.setBlockParameter(Simulink.ID.getFullName([mdl ':10']),'Variance','zeros(12,1)');
p=find_system(mdl,'BlockType','RandomNumber','Name','AccelerationNoise');
in=in.setBlockParameter(p{1},'Variance','zeros(6,1)');
end
