function make_rov_study_reference(study, out)
%MAKE_ROV_STUDY_REFERENCE Four runs with noise and the results of all 180 runs of the BlueROV2 study.
%   study : folder main_study, with the folder MSS-master beside it
%   out   : output MAT-file
% Turn it into oceantwin_core/test/data/rov_study.npz with
%   python tools/mat_to_npz.py out.mat oceantwin_core/test/data/rov_study.npz
% See also make_rov_reference
here=pwd; back=onCleanup(@()cd(here)); cd(study); setup_review;
S=struct;

% Random Number block, seeds of the measurement and of the acceleration noise
m='noise_reference'; new_system(m); done=onCleanup(@()close_system(m,0));
add_block('simulink/Sources/Random Number',[m '/n'],'Mean','0','Variance','[1 1 1 1 1]', ...
    'Seed','[2020101 2020112 2020121 2021501 2021526]','SampleTime','0.05');
add_block('simulink/Sinks/To Workspace',[m '/w'],'VariableName','w','SaveFormat','Array'); add_line(m,'n/1','w/1');
o=sim(m,'StopTime','20','Solver','FixedStepDiscrete','FixedStep','0.05'); S.noise=o.w(1:401,:);

% mode seed route condition: route 1 is the survey, 4 the maneuvers, condition 1 the current
S.cases=[3 20201 1 1;1 20201 1 0;3 20207 4 1;2 20215 4 0];
for j=1:4
    c=S.cases(j,:); o=sim(motionstudy.input(c(1),c(2),c(3),c(4))); assert(isempty(o.ErrorMessage),o.ErrorMessage);
    if c(3)==4, T=180; else, T=120; end
    R=mssstudy.extract(o,T); S.(sprintf('state%d',j))=R.state(1:25:end,:);
    row=authorsurvey.metrics(R,c(1),c(2),c(3),c(4)); S.(sprintf('energy%d',j))=row.Energy_Wh;
end

% Tables of the study: all runs, and the commanded axis in the heave, roll and pitch maneuver
t=readtable('verified_runs.csv');
S.runs=t{:,{'mode','seed','route','condition','North_m','East_m','Depth_m','Roll_deg','Pitch_deg','Yaw_deg','Position_m','Energy_Wh','PeakMotor_N'}};
t=readtable('phase_runs.csv','TextType','string'); part=["heave" "roll" "pitch"]; axis={'Depth_m','Roll_deg','Pitch_deg'}; S.maneuvers=[];
for j=1:3
    q=t(t.route==4&t.phase==part(j),:); S.maneuvers=[S.maneuvers;q.mode q.seed q.condition (j-1)*ones(height(q),1) q.(axis{j})];
end
save(out,'-struct','S','-v7'); fprintf('saved %s\n',out);
end
