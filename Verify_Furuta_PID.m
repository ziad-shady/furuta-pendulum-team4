function trace = Verify_Furuta_PID()
% Run a 4 s, 15 degree PID catch on a temporary CAD copy. No board is used.
% The source models and any open editing sessions are left in place.
root=fileparts(mfilename('fullpath'));
loc=tempname; mkdir(loc);
modelDir=fullfile(loc,'Model'); mkdir(modelDir);
copyfile(fullfile(root,'final cad (1)'),fullfile(loc,'final cad (1)'));
[~,slug]=fileparts(loc);
tmpName=['pidtest_' regexprep(slug,'[^a-zA-Z0-9_]','')];
tmpSlx=fullfile(modelDir,[tmpName '.slx']);
copyfile(fullfile(root,'Model','Furuta_Hold_PID.slx'),tmpSlx);
prev=pwd;
cfg=Simulink.fileGenControl('getConfig');
done=onCleanup(@() restore(tmpName,prev,cfg));
cd(modelDir);
Simulink.fileGenControl('set','CacheFolder',loc,'CodeGenFolder',loc,'createDir',true);
load_system(tmpSlx);
set_param(tmpName,'SimulationMode','normal');
% Record the CAD motor's PWM command at the switch before the dead zone.
motor=[tmpName '/Digital Model/Motor Model'];
add_block('simulink/Sinks/To Workspace',[motor '/CAD PWM trace'],...
    'VariableName','cad_pwm','SaveFormat','Timeseries','SampleTime','0.002');
add_line(motor,'Manual Switch/1','CAD PWM trace/1','autorouting','on');
% The motor input uses abs(torque). The separate relay sets bridge direction.
plant=[tmpName '/Digital Model'];
add_block('simulink/Sinks/To Workspace',[plant '/CAD direction trace'],...
    'VariableName','cad_dir','SaveFormat','Timeseries','SampleTime','0.002');
add_line(plant,'Sign/1','CAD direction trace/1','autorouting','on');
% Set initial pendulum angle = 15 deg (direct balance catch)
set_param([tmpName '/Digital Model/Subsystem1/Encoder'], 'PositionTargetValue', '15');
set_param(tmpName, 'SimMechanicsOpenEditorOnUpdate', 'off', 'StopTime', '4.0', 'MaxStep', '0.001');

% Replace ESP32_Hardware_IO sensing outputs with Digital Model Subsystem1 outputs (closed loop)
delete_line_from([tmpName '/ESP32_Hardware_IO'], 1);
delete_line_from([tmpName '/ESP32_Hardware_IO'], 2);
delete_line_from([tmpName '/ESP32_Hardware_IO'], 3);
delete_line_from([tmpName '/ESP32_Hardware_IO'], 4);
delete_line_from([tmpName '/ESP32_Hardware_IO'], 6);

% Connect Digital Model:1..4 (arm_rad, arm_rad_s, pend_rad, pend_rad_s)
add_line(tmpName, 'Digital Model/1', 'Outport/1', 'autorouting', 'on');
add_line(tmpName, 'Digital Model/1', 'Mux/3', 'autorouting', 'on');

delete_line_to([tmpName '/Digital Model'], 2);
add_line(tmpName, 'Digital Model/2', 'Digital Model/2', 'autorouting', 'on');
add_line(tmpName, 'Digital Model/2', 'Outport1/1', 'autorouting', 'on');
add_line(tmpName, 'Digital Model/2', 'Arm rate/1', 'autorouting', 'on');
% Raw CAD angular velocity bypasses the 70 ms encoder filter. Reproduce it once.
add_block('simulink/Continuous/Transfer Fcn',[tmpName '/Encoder speed filter'],'Numerator','[1]','Denominator','[0.07 1]');
add_line(tmpName,'Digital Model/2','Encoder speed filter/1','autorouting','on');
add_line(tmpName,'Encoder speed filter/1','Arm speed scale/1','autorouting','on');

add_line(tmpName, 'Digital Model/3', 'Wrap_Angle/1', 'autorouting', 'on');

add_line(tmpName, 'Digital Model/4', 'Swing up/2', 'autorouting', 'on');
add_line(tmpName, 'Digital Model/4', 'Outport3/1', 'autorouting', 'on');
add_line(tmpName, 'Digital Model/4', 'Pendulum rate/1', 'autorouting', 'on');

% Bypass startup Down reference wait: feed Zero status = 1 directly into Chart:6
add_block('simulink/Sources/Constant', [tmpName '/Sim_Zero_Done'], ...
    'Value', '1', 'OutDataTypeStr', 'double', 'Position', [620, 410, 650, 435]);
add_line(tmpName, 'Sim_Zero_Done/1', 'Chart/6', 'autorouting', 'on');

% Simulate the mechanical plant with no hardware execution.
set_param([tmpName '/ESP32_Hardware_IO'], 'Commented', 'on');

% Log Outports cleanly via SaveOutput
set_param(tmpName, 'SaveTime', 'on', 'SaveOutput', 'on', 'OutputSaveName', 'yout', ...
    'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on');


set_param([tmpName '/Ctrl_Select'],'Value','3');
fprintf('Running the 15 degree CAD test. Switching PWM may take several minutes.\n');
out=sim(tmpName);
tg=(0:0.002:4)';
arm_deg=rad2deg(interp_ds(out.yout{1},tg));
pend_deg=rad2deg(interp_ds(out.yout{3},tg));
mode=interp_ds(out.yout{7},tg);
selected_Nm=interp_ds(out.yout{8},tg);
[ts,idx]=unique(out.cad_pwm.Time,'last');
pwm=interp1(ts,double(out.cad_pwm.Data(idx)),tg,'nearest','extrap');
[ts,idx]=unique(out.cad_dir.Time,'last');
direction=interp1(ts,double(out.cad_dir.Data(idx)),tg,'nearest','extrap');
pwm=abs(pwm(:)).*direction(:);
trace=table(tg,arm_deg,pend_deg,mode,selected_Nm,pwm,'VariableNames',...
    {'time_s','arm_deg','pend_deg','mode','selected_Nm','pwm'});
fprintf('Balance %.3f s, final mode %d, peak arm %.1f deg, final arm %+.1f deg\n',...
    sum(diff(tg).*(mode(1:end-1)==2)),round(mode(end)),max(abs(arm_deg)),arm_deg(end));
fprintf('Last-second pendulum RMS %.3f deg, peak torque %.3f Nm\n',...
    sqrt(mean(pend_deg(tg>=3).^2)),max(abs(selected_Nm)));
end

function restore(name,prev,cfg)
if bdIsLoaded(name), close_system(name,0); end
cd(prev);
Simulink.fileGenControl('setConfig','config',cfg);
end

function delete_line_from(blk, outIdx)
    ph = get_param(blk, 'PortHandles');
    ln = get_param(ph.Outport(outIdx), 'Line');
    if ln ~= -1, delete_line(ln); end
end

function delete_line_to(blk, inIdx)
    ph = get_param(blk, 'PortHandles');
    ln = get_param(ph.Inport(inIdx), 'Line');
    if ln ~= -1, delete_line(ln); end
end

function y = interp_ds(elem, tg)
    ts = elem.Values;
    [tt, ix] = unique(double(ts.Time(:)), 'last');
    dd = double(ts.Data(:));
    y = interp1(tt, dd(ix), tg, 'nearest', 'extrap');
end
