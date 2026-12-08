function summary = run_sim()
% Runner script for nominal and wheel failure scenario simulation

% This script automatically runs the required scenarios by setting
% the appropriate conditions and generates results.

cfg.model = 'sim_model'; % simulink .slx file in the same folder
cfg.initScript = 'init_sim.m'; % initialization script that sets starting variables/parameters/conditions
cfg.switchBlock = 'sim_model/Controller_Switch'; % for switching b/w PD and LQR
cfg.outputRoot = fullfile(pwd,'sim_results'); % output directory
cfg.runControllers = {'PD','LQR'};
cfg.runNominalHold = true; % Nominal: t_sim (300 s) plus one-orbit hold t_hold (5700 s).
cfg.runAllCaseB = false; % run sim for 4 wheels failed (turn-by-turn) at t=0, each run 300 s.
cfg.runCaseC = false; % Case C: Wheel 1: fails at 20 s, detected at 22 s.
cfg.makeFigures = true;
cfg.saveSimulationOutputs = true; % raw logs for later re-analysis.

% performance acceptance limits
cfg.acceptAtt_mdeg = 50;
cfg.acceptRate_mdeg_s = 10;

cfg.minWheel_rpm = 100; % Operational exclusion band (assumption).
cfg.operatingMax_rpm = 5500; % Operational ceiling (assumption).
cfg.physicalMax_rpm = 6000; % Hardware limit.
cfg.maxWheelTorque_Nm = 0.015;
cfg.plotManeuverEnd_s = 300;


% Read the user's initialization once, in the workspace used by Simulink.
assert(exist(cfg.initScript,'file')==2, ...
    'Set cfg.initScript to the filename/path of your existing initialization script.');
initFullPath = which(cfg.initScript);
if isempty(initFullPath), initFullPath = cfg.initScript; end
assignin('base','attitude_init_path_to_run',initFullPath);
evalin('base','run(attitude_init_path_to_run);');
evalin('base','clear attitude_init_path_to_run');

% sanity check of certain variables/params in the workspace
needed = {'I_B','A','J_w','K_LQR'};
for k = 1:numel(needed)
    assert(evalin('base',['exist(''' needed{k} ''',''var'')'])==1, ...
        'Initialization did not create required base-workspace variable %s.',needed{k});
end
I_B = evalin('base','I_B');
A = evalin('base','A');
J_w = evalin('base','J_w');
assert(isequal(size(I_B),[3 3]) && isequal(size(A),[3 4]), ...
    'Expected I_B 3x3, A 3x4.');

% load the simulink model now
load_system(cfg.model);

if isempty(cfg.switchBlock)
    found = find_system(cfg.model,'LookUnderMasks','all', ...
        'FollowLinks','on','BlockType','ManualSwitch');
    assert(numel(found)==1, ...
        ['Expected exactly one Manual Switch. Found %d. ' ...
         'Set cfg.switchBlock to the exact PD/LQR switch block path.'],numel(found));
    cfg.switchBlock = found{1};
end
assert(strcmp(get_param(cfg.switchBlock,'BlockType'),'ManualSwitch'), ...
    'cfg.switchBlock must identify a Manual Switch block.');

% create output dir
if ~exist(cfg.outputRoot,'dir'), mkdir(cfg.outputRoot); end

cases = struct('name',{},'failed',{},'tFail',{},'tDetect',{},'stopTime',{});
if cfg.runNominalHold
    % init_sim defines a 300 s maneuver plus a separate 5700 s orbit hold.
    % Stop at the sum. A 5700 s stop would fold the slew into one orbit.
    tSim = evalin('base','t_sim');
    tHold = evalin('base','t_hold');
    cfg.plotManeuverEnd_s = tSim;
    cases(end+1) = makeCase( ...
        sprintf('Nominal_%gs_plus_%gs_hold',tSim,tHold), ...
        0,0,0,tSim+tHold);
end
if cfg.runAllCaseB
    for j=1:4
        cases(end+1) = makeCase(sprintf('CaseB_Wheel%d',j),j,0,0,300);
    end
end
if cfg.runCaseC
    cases(end+1) = makeCase('CaseC_Wheel1_t20_detect22',1,20,22,300);
end
assert(~isempty(cases),'No simulation cases enabled.');

% The Manual Switch uses sw='1' for FIRST (upper) input and '0' for SECOND.
% This relies on PD connected to upper and LQR connected to lower input.
summary = table();
for ic=1:numel(cfg.runControllers)
    controller = cfg.runControllers{ic};
    switch upper(controller)
        case 'PD', sw = '1';
        case 'LQR', sw = '0';
        otherwise, error('Unknown controller %s.',controller);
    end
    for is=1:numel(cases)
        c = cases(is);
        runName = sprintf('%s_%s',controller,c.name);
        runDir = fullfile(cfg.outputRoot,runName);
        if ~exist(runDir,'dir'), mkdir(runDir); end
        fprintf('\n=== %s (stop %g s) ===\n',runName,c.stopTime);
        try
            si = Simulink.SimulationInput(cfg.model);
            si = si.setModelParameter('StopTime',num2str(c.stopTime), ...
                'SignalLogging','on','SignalLoggingName','logsout');
            si = si.setBlockParameter(cfg.switchBlock,'sw',sw);
            si = si.setVariable('failed_wheel',c.failed);
            si = si.setVariable('t_fail',c.tFail);
            si = si.setVariable('t_detect',c.tDetect);
            simOut = sim(si);
            if cfg.saveSimulationOutputs
                save(fullfile(runDir,'raw_simulation.mat'),'simOut','-v7.3');
            end
            result = analyzeRun(simOut,I_B,A,J_w,cfg,c,controller,runDir);
            summary = [summary;result];
            writetable(summary,fullfile(cfg.outputRoot,'summary_metrics.csv'));
            fprintf('Settling = %.3f s, torque peak = %.4g Nm, speed peak = %.1f rpm\n', ...
                result.SettlingTime_s,result.PeakWheelTorque_Nm,result.PeakWheelSpeed_rpm);
        catch ME
            warning('Case %s failed: %s',runName,ME.message);
            fid=fopen(fullfile(runDir,'ERROR.txt'),'w');
            if fid~=-1
                fprintf(fid,'%s\n\n%s\n',ME.message,getReport(ME,'extended','hyperlinks','off'));
                fclose(fid);
            end
            result = emptyRow(controller,c);
            summary = [summary;result];
            writetable(summary,fullfile(cfg.outputRoot,'summary_metrics.csv'));
        end
    end
end

% Optional summary subset specifically for worst-case Bonus B classification.
if ~isempty(summary)
    writetable(summary,fullfile(cfg.outputRoot,'summary_metrics.csv'));
    disp(summary(:,{'Controller','Scenario','SettlingTime_s','SettledByEnd', ...
        'PeakWheelTorque_Nm','PeakWheelSpeed_rpm','MinHealthyAbsSpeed_rpm', ...
        'HealthyLowSpeedSamples','PeakMomentumResidual_Nms','ResultStatus'}));
    for ic=1:numel(cfg.runControllers)
        ctrl=cfg.runControllers{ic};
        ix=strcmp(summary.Controller,ctrl) & startsWith(summary.Scenario,'CaseB_') ...
            & strcmp(summary.ResultStatus,'OK');
        if any(ix)
            subset=summary(ix,:);
            times=subset.SettlingTime_s;
            times(isnan(times))=Inf; % No settling by 300 s is worse.
            [~,j]=max(times);
            fprintf('Predicted/observed worst Case B by settling time, %s: %s', ...
                ctrl,subset.Scenario{j});
            if isinf(times(j)), fprintf(' (not settled by 300 s)\n');
            else, fprintf(' (%.3f s)\n',times(j)); end
        end
    end
end
fprintf('\nAll outputs: %s\n',cfg.outputRoot);
end

function c=makeCase(name,failed,tFail,tDetect,stopTime)
c=struct('name',name,'failed',failed,'tFail',tFail, ...
    'tDetect',tDetect,'stopTime',stopTime);
end

function row=emptyRow(controller,c)
row=table({controller},{c.name},c.failed,c.tFail,c.tDetect,NaN,false, ...
    NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,{ 'ERROR' }, ...
    'VariableNames',{'Controller','Scenario','FailedWheel','FailureTime_s', ...
    'DetectionTime_s','SettlingTime_s','SettledByEnd','PeakBodyRate_deg_s', ...
    'PeakWheelTorque_Nm','PeakWheelSpeed_rpm','MinHealthyAbsSpeed_rpm', ...
    'HealthyLowSpeedSamples','HealthyOver5500Samples','PhysicalOverspeedSamples', ...
    'TorqueLimitViolationSamples','PeakHoldAttAxis_mdeg','RMSHoldAttAxis_mdeg', ...
    'PeakHoldRateAxis_mdeg_s','MaxEulerOvershoot_deg', ...
    'PeakMomentumResidual_Nms','ResultStatus'});
end

function row=analyzeRun(simOut,I_B,A,Jw,cfg,c,controller,runDir)
logs=simOut.logsout;
assert(isa(logs,'Simulink.SimulationData.Dataset'), ...
    'No logsout dataset; enable signal logging in the model.');

% All signals below are directly grounded in previously logged model names.
[t,q] = logged(logs,'q_IB',4,[], 'linear');
t=t(:); q=normRows(q); N=numel(t);
[~,qr] = logged(logs,'q_ref',4,t,'previous'); qr=normRows(qr);
[~,omega] = logged(logs,'omega_B',3,t,'linear');
[~,Omega] = logged(logs,'Omega',4,t,'linear');
[~,attE] = logged(logs,'att_axis_mdeg',3,t,'linear');
[~,rateE] = logged(logs,'rate_axis_mdeg_s',3,t,'linear');
[~,uCmd] = logged(logs,'u_cmd',4,t,'previous');
[~,uAct] = logged(logs,'u_limited',4,t,'linear');
[~,tauCmd] = logged(logs,'T_desired',3,t,'previous');
[~,tauWheel] = logged(logs,'T_wheel',3,t,'linear');
[~,distB] = logged(logs,'T_disturbance',3,t,'linear');

% Re-check physical torque-consistency; do NOT silently overwrite logs.
tauFromU = -(A*uAct')';
torqueConsistency = max(sqrt(sum((tauWheel-tauFromU).^2,2)));
if torqueConsistency>1e-5
    warning(['Logged T_wheel differs from -A*u_limited (max %.3g Nm). ' ...
        'Confirm that u_limited is AFTER the physical failure mask.'],torqueConsistency);
end

% Quaternion / Euler state and momentum decomposition.
eul=zeros(N,3); eulRef=zeros(N,3);
HECI=zeros(N,3); distECI=zeros(N,3);
Hbody=(I_B*omega')';
HwheelAxis=Jw*Omega;  % Each wheel's spin-axis angular momentum.
HwheelBody=zeros(N,3,4);
HwheelECI=zeros(N,3,4);
HB=Hbody+(A*(Jw*Omega)')';
for k=1:N
    R=quatToR(q(k,:)');
    eul(k,:)=rotToZYX(R)';
    eulRef(k,:)=rotToZYX(quatToR(qr(k,:)'))';
    HECI(k,:)=(R*HB(k,:)')';
    for j=1:4
        hj=A(:,j)*HwheelAxis(k,j);
        HwheelBody(k,:,j)=hj';
        HwheelECI(k,:,j)=(R*hj)';
    end
    distECI(k,:)=(R*distB(k,:)')';
end
expectedChange=cumtrapz(t,distECI);
measuredChange=HECI-HECI(1,:);
momentumResidual=measuredChange-expectedChange;

% Required criterion: every axis (simultaneously), all remaining times.
inside=all(abs(attE)<=cfg.acceptAtt_mdeg,2) & ...
    all(abs(rateE)<=cfg.acceptRate_mdeg_s,2);
permanent=flipud(cumprod(double(flipud(inside))))>0;
idx=find(permanent,1,'first');
if isempty(idx), settleTime=NaN; else, settleTime=t(idx); end
settled=~isnan(settleTime);

% Hold statistics: from later of 90 s or settling; if never settled,
% use last 10% and document that this is NOT a valid settled-hold period.
if settled, holdStart=max(90,settleTime);
else, holdStart=0.9*c.stopTime; end
hold=t>=holdStart;
if ~any(hold), hold(end)=true; end
holdMax=max(abs(attE(hold,:)),[],'all');
holdRms=sqrt(mean(attE(hold,:).^2,'all'));
holdRateMax=max(abs(rateE(hold,:)),[],'all');

% Euler-angle overshoot (reported in degrees and convention-labelled).
eu=unwrap(eul*pi/180)*180/pi;
er=unwrap(eulRef*pi/180)*180/pi;
start=eu(1,:); target=start+mod(er(end,:)-start+180,360)-180;
direction=sign(target-start);
over=zeros(1,3);
for j=1:3
    if direction(j)~=0
        over(j)=max(0,max(direction(j)*(eu(:,j)-target(j))));
    else
        over(j)=max(abs(eu(:,j)-target(j)));
    end
end

% Healthy-wheel operating-band monitoring.
healthy=setdiff(1:4,c.failed);
sp=abs(Omega)*60/(2*pi);
low=sum(sum(sp(:,healthy)<cfg.minWheel_rpm));
overOp=sum(sum(sp(:,healthy)>cfg.operatingMax_rpm));
overPhysical=sum(sum(sp>cfg.physicalMax_rpm));
overTorque=sum(sum(abs(uAct)>cfg.maxWheelTorque_Nm+1e-9));
minHealthy=min(sp(:,healthy),[],'all');
peakWheelSpeed=max(sp,[],'all');
peakWheelTorque=max(abs(uAct),[],'all');
peakMomentum=max(sqrt(sum(momentumResidual.^2,2)));
peakBodyRate=max(sqrt(sum(omega.^2,2)))*180/pi;

row=table({controller},{c.name},c.failed,c.tFail,c.tDetect,settleTime,settled, ...
    peakBodyRate,peakWheelTorque,peakWheelSpeed,minHealthy, ...
    low,overOp,overPhysical,overTorque,holdMax,holdRms,holdRateMax, ...
    max(over),peakMomentum,{'OK'}, ...
    'VariableNames',{'Controller','Scenario','FailedWheel','FailureTime_s', ...
    'DetectionTime_s','SettlingTime_s','SettledByEnd','PeakBodyRate_deg_s', ...
    'PeakWheelTorque_Nm','PeakWheelSpeed_rpm','MinHealthyAbsSpeed_rpm', ...
    'HealthyLowSpeedSamples','HealthyOver5500Samples','PhysicalOverspeedSamples', ...
    'TorqueLimitViolationSamples','PeakHoldAttAxis_mdeg','RMSHoldAttAxis_mdeg', ...
    'PeakHoldRateAxis_mdeg_s','MaxEulerOvershoot_deg', ...
    'PeakMomentumResidual_Nms','ResultStatus'});
writetable(row,fullfile(runDir,'metrics.csv'));
axisDetails=table({'X';'Y';'Z'}, ...
    max(abs(attE(hold,:)),[],1)', ...
    sqrt(mean(attE(hold,:).^2,1))', ...
    max(abs(rateE(hold,:)),[],1)',over', ...
    'VariableNames',{'Axis','PeakHoldAtt_mdeg','RMSHoldAtt_mdeg', ...
    'PeakHoldRate_mdeg_s','EulerOvershoot_deg'});
writetable(axisDetails,fullfile(runDir,'metrics_per_axis.csv'));

% Save processed arrays for post-processing without re-simulating.
save(fullfile(runDir,'processed_data.mat'),'t','q','qr','eul','eulRef', ...
    'omega','Omega','attE','rateE','uCmd','uAct','tauCmd','tauWheel', ...
    'distB','Hbody','HwheelAxis','HwheelBody','HwheelECI','HB','HECI','distECI', ...
    'expectedChange','measuredChange','momentumResidual','inside','row','-v7.3');

infoFile=fullfile(runDir,'assumptions.txt');
fid=fopen(infoFile,'w');
if fid~=-1
    fprintf(fid,['Controller: %s\nScenario: %s\nFailed wheel: %d\n' ...
        'Physical failure time (s): %g\nDetection time (s): %g\n' ...
        'Acceptance: +/-50 mdeg AND +/-10 mdeg/s on EACH of X,Y,Z.\n' ...
        'Nominal 90-s deadline; BONUS cases do not require 90-s compliance.\n' ...
        'Operating wheel-speed band for healthy wheels: 100 to 5500 rpm (assumed).\n' ...
        'Physical wheel speed limit: 6000 rpm; torque: +/-0.015 Nm.\n' ...
        'Failed wheel remains in angular momentum, with zero applied torque.\n' ...
        'Hold metrics start at t=%g s. If unsettled, last 10%% used only for descriptive metrics.\n' ...
        'Overshoot: max Euler-coordinate excursion beyond the final target in the initial-to-target direction.\n' ...
        'Momentum residual: H_ECI(t)-H_ECI(0)-integral[R_IB*T_dist]dt.\n' ...
        'Samples counts depend on solver/logging density; do not interpret as time durations.\n'], ...
        controller,c.name,c.failed,c.tFail,c.tDetect,holdStart);
    fclose(fid);
end

if cfg.makeFigures
    makePlots(t,eul,eulRef,q,qr,omega,attE,rateE,Omega, ...
        uCmd,uAct,tauCmd,tauWheel,HwheelAxis,Hbody,HECI, ...
        expectedChange,measuredChange,momentumResidual,inside,cfg,runDir);
end
end

function [t,y]=logged(logs,name,ncomp,tGrid,method)
item=logs.get(name);
if isempty(item)
    error('Missing logged signal "%s". Log the corresponding line and give it this exact name.',name);
end
v=item.Values;
assert(isa(v,'timeseries'),'Expected timeseries for %s (DatasetSignalFormat=timeseries).',name);
t=v.Time(:); raw=double(v.Data);
nt=numel(t);
if nt==1 && numel(raw)==ncomp
    y=reshape(raw,1,ncomp);
elseif size(raw,1)==nt && numel(raw)==nt*ncomp
    y=reshape(raw,nt,ncomp);
elseif size(raw,ndims(raw))==nt && numel(raw)==nt*ncomp
    y=reshape(raw,ncomp,nt)';
else
    error('Signal %s size %s inconsistent with %d time samples x %d components.', ...
        name,mat2str(size(raw)),nt,ncomp);
end
if isempty(tGrid), return; end
[tU,ia]=unique(t,'stable'); yU=y(ia,:);
if numel(tU)==1
    y=repmat(yU(1,:),numel(tGrid),1);
else
    y=interp1(tU,yU,tGrid,method,'extrap');
end
t=tGrid;
end

function q=normRows(q)
n=sqrt(sum(q.^2,2));
assert(all(n>0),'Quaternion zero norm in logs.');
q=q./n;
end
function R=quatToR(q)
q=q/norm(q); w=q(1);v=q(2:4);
S=[0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];
R=(w*w-dot(v,v))*eye(3)+2*(v*v')+2*w*S;
end
function r=rotToZYX(R)
pitch=asin(max(-1,min(1,-R(3,1))));
roll=atan2(R(3,2),R(3,3));
yaw=atan2(R(2,1),R(1,1));
r=180/pi*[roll;pitch;yaw];
end

function makePlots(t,eul,eulRef,q,qr,omega,attE,rateE,Omega, ...
    uCmd,uAct,tauCmd,tauWheel,HwheelAxis,Hbody,HECI, ...
    expectedChange,measuredChange,momentumResidual,inside,cfg,folder)
% White axes and figure backgrounds irrespective of MATLAB dark theme.
% Nominal runs are drawn as two windows so the 300 s slew is not
% compressed onto the 5700 s orbit-hold axis, and so each window
% autoscales from its own samples.
manEnd=min(max(t),cfg.plotManeuverEnd_s);
drawWindow(t,eul,eulRef,q,qr,omega,attE,rateE,Omega, ...
    uCmd,uAct,tauCmd,tauWheel,HwheelAxis,Hbody,HECI, ...
    expectedChange,measuredChange,momentumResidual,inside,cfg,folder, ...
    [0 manEnd],'maneuver');
if max(t)>manEnd+1e-9
    drawWindow(t,eul,eulRef,q,qr,omega,attE,rateE,Omega, ...
        uCmd,uAct,tauCmd,tauWheel,HwheelAxis,Hbody,HECI, ...
        expectedChange,measuredChange,momentumResidual,inside,cfg,folder, ...
        [manEnd max(t)],'hold');
end
end

function drawWindow(t,eul,eulRef,q,qr,omega,attE,rateE,Omega, ...
    uCmd,uAct,tauCmd,tauWheel,HwheelAxis,Hbody,HECI, ...
    expectedChange,measuredChange,momentumResidual,inside,cfg,folder, ...
    window,mode)
rpm=60/(2*pi);
span=sprintf('%g-%g s',window(1),window(2));
momentumLegend={'Measured change','Disturbance integral'};
momentumNote=['Solid: measured change in total ECI angular momentum, H_ECI(t) - H_ECI(0), body plus all wheels. ' ...
    'Dashed: momentum the disturbance has delivered, the time integral of T_d expressed in ECI. ' ...
    'Both curves are momentum (N m s), not torque. They overlap when the momentum gained equals the momentum the disturbance added.'];
if strcmp(mode,'maneuver')
    paired(t,eul,eulRef,{'Roll','Pitch','Yaw'}, ...
        ['Euler attitude (ZYX), ' span], ...
        folder,'01_Euler_maneuver.png',window);
    paired(t,q,qr,{'q0','q1','q2','q3'}, ...
        ['Quaternion actual vs reference, ' span], ...
        folder,'02_Quaternions_maneuver.png',window);
    traces(t,attE,{'X','Y','Z'}, ...
        ['Per-axis attitude error (mdeg), ' span], ...
        folder,'03_Attitude_error.png',window,cfg.acceptAtt_mdeg);
    traces(t,rateE,{'X','Y','Z'}, ...
        ['Per-axis rate error (mdeg/s), ' span], ...
        folder,'04_Rate_error.png',window,cfg.acceptRate_mdeg_s);
    traces(t,omega*180/pi,{'X','Y','Z'}, ...
        ['Body angular rate (deg/s), ' span], ...
        folder,'05_Body_rate.png',window,[]);
    wheelSpeeds(t,Omega*rpm,folder,'06_Wheel_speed.png',window,cfg);
    paired(t,uAct,uCmd,{'W1','W2','W3','W4'}, ...
        ['Wheel torque: applied vs commanded (Nm), ' span], ...
        folder,'07_Wheel_torques.png',window, ...
        {'Applied','Commanded'});
    paired(t,tauWheel,tauCmd,{'X','Y','Z'}, ...
        ['Body control torque: achieved vs desired (Nm), ' span], ...
        folder,'08_Body_torques.png',window, ...
        {'Achieved','Desired'});
    traces(t,HwheelAxis,{'W1','W2','W3','W4'}, ...
        ['Wheel spin-axis momenta (N m s), ' span], ...
        folder,'09_Wheel_momenta.png',window,[]);
    traces(t,Hbody,{'X','Y','Z'}, ...
        ['Spacecraft body momentum (N m s), ' span], ...
        folder,'10_Body_momentum.png',window,[]);
    traces(t,HECI,{'X','Y','Z'}, ...
        ['Total momentum in ECI (N m s), ' span], ...
        folder,'11_ECI_momentum.png',window,[]);
    paired(t,measuredChange,expectedChange,{'X','Y','Z'}, ...
        ['ECI momentum change: measured vs disturbance integral (N m s), ' span], ...
        folder,'12_ECI_disturbance_balance.png',window, ...
        momentumLegend,momentumNote);
    traces(t,momentumResidual,{'X','Y','Z'}, ...
        ['ECI momentum balance residual (N m s), ' span], ...
        folder,'13_Momentum_residual.png',window,[]);
    traces(t,double(inside),{'All-axis pass'}, ...
        ['Per-axis pointing and rate acceptance, ' span], ...
        folder,'14_Acceptance.png',window,[]);
else
    paired(t,eul,eulRef,{'Roll','Pitch','Yaw'}, ...
        ['Euler attitude — orbit hold (deg), ' span], ...
        folder,'15_Euler_orbit_hold.png',window);
    traces(t,attE,{'X','Y','Z'}, ...
        ['Attitude error — orbit hold (mdeg), ' span], ...
        folder,'16_Attitude_orbit_hold.png',window,cfg.acceptAtt_mdeg);
    traces(t,rateE,{'X','Y','Z'}, ...
        ['Rate error — orbit hold (mdeg/s), ' span], ...
        folder,'17_Rate_orbit_hold.png',window,cfg.acceptRate_mdeg_s);
    wheelSpeeds(t,Omega*rpm,folder,'18_Wheel_speed_orbit_hold.png',window,cfg);
    traces(t,HwheelAxis,{'W1','W2','W3','W4'}, ...
        ['Wheel spin-axis momenta — orbit hold (N m s), ' span], ...
        folder,'19_Wheel_momenta_orbit_hold.png',window,[]);
    traces(t,Hbody,{'X','Y','Z'}, ...
        ['Spacecraft body momentum — orbit hold (N m s), ' span], ...
        folder,'20_Body_momentum_orbit_hold.png',window,[]);
    traces(t,HECI,{'X','Y','Z'}, ...
        ['Total momentum in ECI — orbit hold (N m s), ' span], ...
        folder,'21_ECI_momentum_orbit_hold.png',window,[]);
    paired(t,measuredChange,expectedChange,{'X','Y','Z'}, ...
        ['ECI momentum change, orbit hold (N m s), ' span], ...
        folder,'22_ECI_disturbance_balance_orbit_hold.png',window, ...
        momentumLegend,momentumNote);
    traces(t,momentumResidual,{'X','Y','Z'}, ...
        ['ECI momentum balance residual — orbit hold (N m s), ' span], ...
        folder,'23_Momentum_residual_orbit_hold.png',window,[]);
end
end

function f=whiteFigure()
f=figure('Visible','off','Color',[1 1 1], ...
    'Position',[50 50 1200 720],'InvertHardcopy','off');
set(f,'DefaultAxesColor',[1 1 1], ...
    'DefaultAxesXColor',[0.15 0.18 0.22], ...
    'DefaultAxesYColor',[0.15 0.18 0.22], ...
    'DefaultAxesGridColor',[0.75 0.78 0.82], ...
    'DefaultTextColor',[0.12 0.15 0.20]);
end
function prepareAxis(ax,window)
set(ax,'Color',[1 1 1],'XColor',[0.15 0.18 0.22], ...
    'YColor',[0.15 0.18 0.22],'GridColor',[0.75 0.78 0.82]);
grid(ax,'on'); xlim(ax,[window(1) window(2)]);
end

function [tc,varargout]=clipWindow(t,window,varargin)
mask=(t>=window(1)) & (t<=window(2));
if ~any(mask)
    mask(end)=true;
end
tc=t(mask);
varargout=cell(1,numel(varargin));
for k=1:numel(varargin)
    y=varargin{k};
    varargout{k}=y(mask,:);
end
end


% function paired(t,actual,reference,labels,ttl,folder,filename,tEnd)
% f=whiteFigure(); n=size(actual,2);
% for j=1:n
%     ax=subplot(n,1,j);
%     plot(ax,t,actual(:,j),'-','LineWidth',1.3);hold(ax,'on');
%     plot(ax,t,reference(:,j),'--','LineWidth',1.15);
%     prepareAxis(ax,tEnd); ylabel(ax,labels{j});
%     if j==1
%         title(ax,ttl,'Color',[0.12 0.15 0.2]);
%         legend(ax,{'Actual','Reference'},'Location','best');
%     end
%     if j==n,xlabel(ax,'Time (s)');end
% end
% print(f,fullfile(folder,filename),'-dpng','-r150');close(f);
% end

function paired(t,actual,reference,labels,ttl,folder,filename,window,legendNames,note)

if nargin < 9 || isempty(legendNames)
    legendNames = {'Actual','Reference'};
end
if nargin < 10
    note = '';
end

[t,actual,reference]=clipWindow(t,window,actual,reference);

f = whiteFigure();
if ~isempty(note)
    set(f,'Position',[50 50 1200 840]);
end
n = size(actual,2);
ax = gobjects(n,1);

for j = 1:n
    ax(j) = subplot(n,1,j);

    plot(ax(j),t,actual(:,j),'-', ...
        'Color',[0 0.447 0.741], ...
        'LineWidth',1.3);
    hold(ax(j),'on');

    plot(ax(j),t,reference(:,j),'--', ...
        'Color',[0.85 0.325 0.098], ...
        'LineWidth',1.15);

    prepareAxis(ax(j),window);
    ylabel(ax(j),labels{j});

    if j == 1
        title(ax(j),ttl);
        legend(ax(j),legendNames,'Location','best');
    end

    if j == n
        xlabel(ax(j),'Time (s)');
    end
end

if ~isempty(note)
    % Leave a strip under the axes for the plain-language description.
    bottom = 0.12;
    top = 0.90;
    slot = (top-bottom)/n;
    for j = 1:n
        ax(j).Position = [0.11, top-j*slot+0.22*slot, 0.84, 0.72*slot];
    end
    annotation(f,'textbox',[0.08 0.005 0.88 0.085], ...
        'String',note, ...
        'Interpreter','none', ...
        'EdgeColor','none', ...
        'FontSize',9, ...
        'Color',[0.12 0.15 0.2], ...
        'VerticalAlignment','middle', ...
        'HorizontalAlignment','left', ...
        'FitBoxToText','off');
end

print(f,fullfile(folder,filename),'-dpng','-r150');
close(f);

end

function traces(t,y,labels,ttl,folder,filename,window,limit)
[t,y]=clipWindow(t,window,y);
f=whiteFigure();ax=axes(f);
plot(ax,t,y,'LineWidth',1.2);hold(ax,'on');
if ~isempty(limit)
    yline(ax,limit,'r--','LineWidth',0.9);
    yline(ax,-limit,'r--','LineWidth',0.9);
end
if window(1)<=90 && window(2)>=90
    xline(ax,90,'k:', ...
        '90 sec', ...
        'LabelVerticalAlignment','bottom', ...
        'HandleVisibility','off');
end
prepareAxis(ax,window);
title(ax,ttl,'Color',[0.12 0.15 0.2]);xlabel(ax,'Time (s)');
legend(ax,labels,'Location','best');
print(f,fullfile(folder,filename),'-dpng','-r150');close(f);
end

function wheelSpeeds(t,wrpm,folder,filename,window,cfg)
[t,wrpm]=clipWindow(t,window,wrpm);
f=whiteFigure();ax=axes(f);
plot(ax,t,wrpm,'LineWidth',1.15);hold(ax,'on');
yline(ax,cfg.minWheel_rpm,'r:');
yline(ax,-cfg.minWheel_rpm,'r:');
yline(ax,cfg.operatingMax_rpm,'Color',[0.85 0.45 0.1],'LineStyle','--');
yline(ax,-cfg.operatingMax_rpm,'Color',[0.85 0.45 0.1],'LineStyle','--');
yline(ax,cfg.physicalMax_rpm,'k--');
yline(ax,-cfg.physicalMax_rpm,'k--');
prepareAxis(ax,window);
title(ax,sprintf('Wheel speeds and operating boundaries (rpm), %g-%g s', ...
    window(1),window(2)));
xlabel(ax,'Time (s)');ylabel(ax,'Wheel speed (rpm)');
legend(ax,{'Wheel 1','Wheel 2','Wheel 3','Wheel 4'},'Location','best');
print(f,fullfile(folder,filename),'-dpng','-r150');close(f);
end
