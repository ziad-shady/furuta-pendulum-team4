function fig = Run_Furuta(mode)
% Run_Furuta('demo') runs offline. Run_Furuta('cad') replays Simscape data.
% Run_Furuta('live') opens the discrete ESP32 project and waits for telemetry.
% Run_Furuta('recover') also backs up and reloads a stopped, older ESP32
% model from this project if it is missing the three-controller design.
% This function never starts a model, builds, uploads or connects to hardware.
if nargin==0, mode='demo'; end
mode=validatestring(mode,{'demo','cad','live','recover','replay','udp'});
root=fileparts(mfilename('fullpath'));
mdl='Furuta_Hold_PID_ESP32';
file=fullfile(root,'Model',[mdl '.slx']);
% Close only the old dashboard window, including stale callback closures.
old=findall(groot,'Type','figure','Tag','FurutaDigitalTwinDashboard');
if ~isempty(old), close(old); end
if ismember(mode,{'live','recover'})
    assert(isfile(file),'Missing hardware model %s',file);
    if bdIsLoaded(mdl)
        assert(strcmpi(get_param(mdl,'FileName'),file), ...
            'A different copy of %s is open. Preserve its edits and close it before continuing.',mdl);
        if ~current_design(mdl)
            assert(strcmp(get_param(mdl,'SimulationStatus'),'stopped'),...
                'Stop Monitor & Tune first. The older session has been left running.');
            assert(strcmp(mode,'recover'),...
                'The stopped model is an older design. Run Run_Furuta(''recover'') to back it up and reopen the saved version.');
            backup=backup_folder(root);
            preserve_autosave(file,backup)
            % Save As uses a distinct name. Never save stale blocks to file.
            copyName=['old_esp32_' datestr(now,'yyyymmdd_HHMMSSFFF')];
            dest=fullfile(backup,[copyName '.slx']);
            save_system(mdl,dest);
            assert(isfile(dest),'Backup failed. Reload cancelled.');
            fprintf('Preserved the previous session in %s\n',dest);
            if bdIsLoaded(copyName) && strcmpi(get_param(copyName,'FileName'),dest)
                close_system(copyName,0);
            end
            if bdIsLoaded(mdl)
                assert(strcmp(get_param(mdl,'Dirty'),'off'),'The model still has unsaved edits. Reload cancelled.');
                close_system(mdl,0);
            end
        end
    elseif strcmp(mode,'recover') && isfile([file '.autosave'])
        preserve_autosave(file,backup_folder(root));
    end
    if ~bdIsLoaded(mdl), load_system(file); end
    assert(strcmpi(get_param(mdl,'FileName'),file) && current_design(mdl),...
        'The saved ESP32 model is missing the current selector or PID. Use the updated project copy.');
    assert(strcmp(get_param(mdl,'Solver'),'FixedStepDiscrete') && ...
           abs(str2double(get_param(mdl,'FixedStep'))-0.002)<1e-12 && ...
           strcmp(get_param(mdl,'SystemTargetFile'),'ert.tlc') && ...
           strcmp(get_param(mdl,'HardwareBoard'),'ESP32-WROOM(Arduino Compatible)'),...
           'Expected the fixed-step 500 Hz ESP32 configuration. No build started.');
    open_system(mdl);
    fprintf('Verified %s at 500 Hz. Monitor & Tune belongs on this model only.\n',file);
    mode='live';
end
fig=Furuta_Digital_Twin_Dashboard(mode);
end

function ok=current_design(m)
ok=all(cellfun(@(n)getSimulinkBlockHandle([m '/' n])~=-1, ...
    {'Ctrl_Select','Controller_Mux','Discrete PID Controller','PP Gain'}));
end

function folder=backup_folder(root)
folder=fullfile(root,'Recovery',datestr(now,'yyyymmdd_HHMMSSFFF'));
assert(~isfolder(folder),'A recovery folder with this timestamp already exists.');
[ok,msg]=mkdir(folder);
assert(ok,'%s',msg);
end

function preserve_autosave(file,backup)
if isfile([file '.autosave'])
    copyfile([file '.autosave'],fullfile(backup,'old_autosave.slx'));
    fprintf('Preserved autosave in %s\n',backup);
end
end
