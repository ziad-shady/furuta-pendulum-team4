function fig = Furuta_Digital_Twin_Dashboard(modeArg)
% FURUTA_DIGITAL_TWIN_DASHBOARD  Fast single-window 3D digital twin & live dashboard.
%
% Features (MCT411/MCT413s/MCT414 Fall 2026 Grading Rubric Items 1 & 2):
%   - Live 3-controller selector: 1 = LQR | 2 = Pole Placement | 3 = PID
%     (updates Furuta_Hold_PID_ESP32 / Furuta_Hold_PID live, including XCP Monitor & Tune!)
%   - Single unified dark-theme window with embedded Simscape Multibody CAD assembly
%     (L0 = 124.55 mm, L = 180 mm, hub z = 55.64 mm) driven directly by live signals.
%   - SDI reader for the 50 Hz 17-channel FurutaLive stream.
%     The active model provides controller selection. The stream supplies motion.
%   - Wall-clock-synced 500 Hz Demo mode (reads tuned gains from base workspace if
%     Tune_Furuta_Controllers.m was run) and fast CSV Replay + UDP port 5005.
%
% Usage:
%   Furuta_Digital_Twin_Dashboard           % Ready for Live Monitor & Tune (SDI)
%   Furuta_Digital_Twin_Dashboard('demo')   % Built-in 500 Hz 3-controller demo
%   Furuta_Digital_Twin_Dashboard('cad')    % Replay the recorded Simscape PID catch
%   Furuta_Digital_Twin_Dashboard('replay') % Opens CSV replay picker
%   Furuta_Digital_Twin_Dashboard('live')   % Connects to active SDI run immediately
%   Furuta_Digital_Twin_Dashboard('udp')    % Listens on UDP port 5005
%
% Closing this window does NOT stop an attached ESP32; use your hardware disable.

    if nargin < 1, modeArg = ''; end

    %% Motor constants (ESP32_Hardware_IO/Actuation/MATLAB Function3)
    k_hw = 12 * 60 / (2 * pi * 255);
    R_hw = 14.095;

    %% Color palette
    C.bg       = [0.065 0.082 0.110];
    C.panel    = [0.100 0.125 0.165];
    C.border   = [0.220 0.270 0.345];
    C.text     = [0.920 0.945 0.980];
    C.muted    = [0.580 0.650 0.750];
    C.accent   = [0.230 0.660 0.980];
    C.arm      = [0.850 0.670 0.260];
    C.steel    = [0.780 0.830 0.890];
    C.st_zero  = [0.500 0.560 0.660];
    C.st_swing = [0.980 0.670 0.160];
    C.st_bal   = [0.190 0.830 0.490];
    C.st_err   = [0.950 0.300 0.300];
    C.btn_off  = [0.155 0.195 0.260];
    C.ctrl_col = {[0.14 0.56 0.76], [0.46 0.40 0.86], [0.14 0.64 0.43]};
    C.ctrl_short = {'LQR', 'PP', 'PID'};
    C.ctrl_long  = {'LQR', 'Pole Placement', 'PID'};

    %% Shared state struct
    S = struct();
    S.running        = false;
    S.source         = 'live';
    S.ctrl_select    = 3;       % 1=LQR, 2=Pole Placement, 3=PID
    S.ctrl_ready     = false;
    projectDir = fileparts(mfilename('fullpath'));
    S.win_s          = 12.0;
    S.max_pts        = 600;     % 12 s @ 50 Hz
    S.n_pts          = 0;
    S.t              = zeros(S.max_pts, 1);
    S.th0_deg        = zeros(S.max_pts, 1);
    S.th1_deg        = zeros(S.max_pts, 1);
    S.u_nm           = zeros(S.max_pts, 1);
    S.pwm            = zeros(S.max_pts, 1);
    S.mode           = zeros(S.max_pts, 1);
    S.entries        = 0;
    S.longest_s      = 0;
    S.run_len        = 0;
    S.prev_mode      = 0;
    % UI color cache (avoid redundant graphics property writes)
    S.last_ui_mode   = -99;
    S.last_ui_ctrl   = -99;
    S.last_sync_txt  = '';
    S.tick_count     = 0;
    S.avg_ms         = 0;
    % Live SDI state (cached handle to single 50 Hz FurutaLive signal)
    S.sdi_run_id     = [];
    S.sdi_mdl        = '';
    S.sdi_live_sig   = [];
    S.sdi_is_live17  = false;
    S.sdi_fb_sigs    = struct('pend', [], 'arm', [], 'arm_w', [], 'pwm', [], 'mode', []);
    S.last_board_t   = -inf;
    S.last_fresh_tic = tic;
    S.last_poll_tic  = tic;
    S.read_tic = tic; S.points = -1;
    % Replay state
    S.rep            = [];
    S.rep_t0         = [];
    S.rep_last_t     = -inf;
    % Demo state (wall-clock paced 500 Hz 3-controller sim)
    S.demo           = init_demo(S.ctrl_select);
    S.demo_t0        = [];
    S.demo_decim     = 0;
    % UDP state
    S.udp            = [];
    % Timer
    S.timer          = [];

    %% Main figure (single unified window, fast OpenGL renderer)
    old = findall(groot, 'Type', 'figure', 'Tag', 'FurutaDigitalTwinDashboard');
    if ~isempty(old), close(old); end

    fig = figure( ...
        'Name', 'Furuta Pendulum — Digital Twin & Live Dashboard', ...
        'NumberTitle', 'off', ...
        'MenuBar', 'none', ...
        'ToolBar', 'figure', ...
        'Color', C.bg, ...
        'Renderer', 'opengl', ...
        'Position', [60, 45, 1340, 780], ...
        'Tag', 'FurutaDigitalTwinDashboard', ...
        'DeleteFcn', @on_close);

    %% Header bar
    hdr = uipanel(fig, 'Units', 'normalized', 'Position', [0.012 0.922 0.976 0.066], ...
        'BackgroundColor', C.panel, 'BorderType', 'line', 'HighlightColor', C.border);

    uicontrol(hdr, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [0.012 0.14 0.34 0.72], 'HorizontalAlignment', 'left', ...
        'String', 'FURUTA PENDULUM  |  DIGITAL TWIN & DASHBOARD', ...
        'FontSize', 12.2, 'FontWeight', 'bold', 'ForegroundColor', C.text, ...
        'BackgroundColor', C.panel);

    srcPop = uicontrol(hdr, 'Style', 'popupmenu', 'Units', 'normalized', ...
        'Position', [0.365 0.22 0.205 0.56], 'FontSize', 9.5, ...
        'String', {'Live: Monitor & Tune (SDI)', 'Replay: CSV Recording', 'Demo: 500 Hz 3-Ctrl Sim', 'Live: UDP Port 5005'}, ...
        'BackgroundColor', [0.16 0.20 0.26], 'ForegroundColor', C.text, ...
        'Callback', @on_source_change);

    btnStart = uicontrol(hdr, 'Style', 'pushbutton', 'Units', 'normalized', ...
        'Position', [0.585 0.18 0.092 0.64], 'String', 'Start', ...
        'FontSize', 9.5, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.14 0.56 0.35], 'ForegroundColor', [1 1 1], ...
        'Callback', @on_start);

    uicontrol(hdr, 'Style', 'pushbutton', 'Units', 'normalized', ...
        'Position', [0.684 0.18 0.074 0.64], 'String', 'Stop', ...
        'FontSize', 9.5, 'BackgroundColor', [0.58 0.20 0.22], 'ForegroundColor', [1 1 1], ...
        'Callback', @on_stop);

    uicontrol(hdr, 'Style', 'pushbutton', 'Units', 'normalized', ...
        'Position', [0.765 0.18 0.078 0.64], 'String', 'Load CSV', ...
        'FontSize', 9.0, 'BackgroundColor', [0.18 0.24 0.33], 'ForegroundColor', C.text, ...
        'Callback', @on_load_csv);

    uicontrol(hdr, 'Style', 'pushbutton', 'Units', 'normalized', ...
        'Position', [0.850 0.18 0.068 0.64], 'String', 'Push!', ...
        'FontSize', 9.0, 'TooltipString', 'Apply disturbance torque impulse (Demo mode)', ...
        'BackgroundColor', [0.65 0.43 0.12], 'ForegroundColor', [1 1 1], ...
        'Callback', @on_push);

    uicontrol(hdr, 'Style', 'pushbutton', 'Units', 'normalized', ...
        'Position', [0.925 0.18 0.065 0.64], 'String', 'Reset Cam', ...
        'FontSize', 8.5, 'BackgroundColor', [0.18 0.24 0.33], 'ForegroundColor', C.text, ...
        'Callback', @on_reset_cam);

    %% Controller Selector Strip + Sync Badge
    ctrlBar = uipanel(fig, 'Units', 'normalized', 'Position', [0.012 0.866 0.976 0.048], ...
        'BackgroundColor', C.panel, 'BorderType', 'line', 'HighlightColor', C.border);

    uicontrol(ctrlBar, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [0.012 0.14 0.100 0.72], 'HorizontalAlignment', 'left', ...
        'String', 'CONTROLLER:', 'FontSize', 9.0, 'FontWeight', 'bold', ...
        'ForegroundColor', C.muted, 'BackgroundColor', C.panel);

    btnCtrl = gobjects(1, 3);
    btnCtrl(1) = uicontrol(ctrlBar, 'Style', 'pushbutton', 'Units', 'normalized', ...
        'Position', [0.115 0.13 0.122 0.74], 'String', '1: LQR', ...
        'FontSize', 9.5, 'FontWeight', 'bold', ...
        'BackgroundColor', C.btn_off, 'ForegroundColor', C.muted, ...
        'Callback', @(~,~) on_ctrl_select(1, true));

    btnCtrl(2) = uicontrol(ctrlBar, 'Style', 'pushbutton', 'Units', 'normalized', ...
        'Position', [0.245 0.13 0.155 0.74], 'String', '2: Pole Placement', ...
        'FontSize', 9.5, 'FontWeight', 'bold', ...
        'BackgroundColor', C.btn_off, 'ForegroundColor', C.muted, ...
        'Callback', @(~,~) on_ctrl_select(2, true));

    btnCtrl(3) = uicontrol(ctrlBar, 'Style', 'pushbutton', 'Units', 'normalized', ...
        'Position', [0.408 0.13 0.122 0.74], 'String', '3: PID', ...
        'FontSize', 9.5, 'FontWeight', 'bold', ...
        'BackgroundColor', C.ctrl_col{3}, 'ForegroundColor', [1 1 1], ...
        'Callback', @(~,~) on_ctrl_select(3, true));

    lblSync = uicontrol(ctrlBar, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [0.555 0.15 0.432 0.70], 'HorizontalAlignment', 'right', ...
        'String', 'SYNC: WAITING', 'FontSize', 9.0, 'FontWeight', 'bold', ...
        'ForegroundColor', C.muted, 'BackgroundColor', C.panel);

    %% Left panel: Embedded 3D Digital Twin (fast orthographic OpenGL)
    twinPanel = uipanel(fig, 'Units', 'normalized', 'Position', [0.012 0.052 0.470 0.806], ...
        'BackgroundColor', C.panel, 'BorderType', 'line', 'HighlightColor', C.border, ...
        'Title', ' Simscape Multibody  |  Furuta CAD   ·   Upright = 0° ', ...
        'ForegroundColor', C.muted, 'FontSize', 9.5);

    ax3 = axes('Parent', twinPanel, 'Units', 'normalized', ...
        'Position', [0.095 0.115 0.885 0.835], ...
        'Color', [0.055 0.070 0.095], 'XColor', C.muted, 'YColor', C.muted, 'ZColor', C.muted, ...
        'GridColor', [0.22 0.28 0.36], 'GridAlpha', 0.45, 'Box', 'off', ...
        'Projection', 'orthographic');
    hold(ax3, 'on'); grid(ax3, 'on'); axis(ax3, 'equal');
    xlim(ax3, [-0.24 0.24]); ylim(ax3, [-0.24 0.24]); zlim(ax3, [-0.01 0.62]);
    xlabel(ax3, 'X (m)', 'Color', C.muted, 'FontSize', 8);
    ylabel(ax3, 'Y (m)', 'Color', C.muted, 'FontSize', 8);
    zlabel(ax3, 'Z (m)', 'Color', C.muted, 'FontSize', 8);
    view(ax3, [38, 22]);
    rotate3d(ax3, 'on');

    % The cached surfaces retain the CAD file frames and model colors.
    twin=Furuta_Simscape_View(ax3);
    torq_arc=plot3(NaN,NaN,NaN,'-','Color',C.accent,'LineWidth',3,'Parent',twin.arm);
    camlight(ax3,'headlight');
    light('Parent',ax3,'Position',[-1 -0.3 1],'Style','infinite','Color',[0.55 0.6 0.7]);
    axis(ax3,'vis3d');
    startViewAngle = ax3.CameraViewAngle;
    lblTwinInfo = uicontrol(twinPanel, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [0.02 0.012 0.96 0.055], 'HorizontalAlignment', 'center', ...
        'String', 't = 0.00 s   |   ZEROING   |   θ1 = +180.00 deg   |   θ0 = +0.0 deg   |   u = +0.000 N·m   |   PWM = +0', ...
        'FontSize', 9.0, 'ForegroundColor', C.text, 'BackgroundColor', C.panel);

    %% Right panel: 6 KPI cards + 3 rolling plots
    rightPanel = uipanel(fig, 'Units', 'normalized', 'Position', [0.494 0.052 0.494 0.806], ...
        'BackgroundColor', C.panel, 'BorderType', 'line', 'HighlightColor', C.border, ...
        'Title', ' Live Signals & Hybrid State ', 'ForegroundColor', C.muted, 'FontSize', 9.5);

    [kpiStateBg, kpiStateTxt, kpiStateLbl] = make_kpi(rightPanel, [0.015 0.862 0.205 0.118], 'HYBRID STATE', 'ZEROING', C.st_zero);
    [~, kpiTh1]  = make_kpi(rightPanel, [0.228 0.862 0.145 0.118], 'θ1  PENDULUM', '+180.0°', C.panel);
    [~, kpiTh0]  = make_kpi(rightPanel, [0.381 0.862 0.145 0.118], 'θ0  ARM', '+0.0°', C.panel);
    [~, kpiU]    = make_kpi(rightPanel, [0.534 0.862 0.155 0.118], 'CONTROL  u', '0.000 N·m', C.panel);
    [~, kpiPwm]  = make_kpi(rightPanel, [0.697 0.862 0.125 0.118], 'SIGNED PWM', '0', C.panel);
    [~, kpiHold] = make_kpi(rightPanel, [0.830 0.862 0.155 0.118], 'HOLD / CATCHES', '0.00 s (0)', C.panel);

    % Plot 1: Pendulum angle theta1
    axTh1 = make_plot_axes(rightPanel, [0.095 0.592 0.880 0.232], 'Pendulum Angle θ1 (deg)', C);
    yline(axTh1,  16, '--', 'Color', [0.19 0.83 0.49 0.7], 'LineWidth', 0.9);
    yline(axTh1, -16, '--', 'Color', [0.19 0.83 0.49 0.7], 'LineWidth', 0.9);
    yline(axTh1,  34, ':',  'Color', [0.95 0.35 0.35 0.65], 'LineWidth', 0.9);
    yline(axTh1, -34, ':',  'Color', [0.95 0.35 0.35 0.65], 'LineWidth', 0.9);
    yline(axTh1,   0, '-',  'Color', [0.35 0.42 0.52], 'LineWidth', 0.7);
    lnTh1 = plot(axTh1, NaN, NaN, 'Color', [0.23 0.78 0.98], 'LineWidth', 1.6);
    ylim(axTh1, [-195 195]);
    text(axTh1, 0.99, 0.90, 'dashed = ±16° catch | dotted = ±34° drop', 'Units', 'normalized', ...
        'HorizontalAlignment', 'right', 'Color', C.muted, 'FontSize', 7.4);

    % Plot 2: Arm angle theta0
    axTh0 = make_plot_axes(rightPanel, [0.095 0.315 0.880 0.218], 'Motor Arm Angle θ0 (deg)', C);
    yline(axTh0, 0, '-', 'Color', [0.35 0.42 0.52], 'LineWidth', 0.7);
    lnTh0 = plot(axTh0, NaN, NaN, 'Color', C.arm, 'LineWidth', 1.6);

    % Plot 3: Signed PWM (counts) with ±195 limit and ±40 dead-zone guides
    axU = make_plot_axes(rightPanel, [0.095 0.055 0.880 0.202], 'Signed PWM (counts)', C);
    yline(axU,  195, '--', 'Color', [0.95 0.35 0.35 0.65], 'LineWidth', 0.9);
    yline(axU, -195, '--', 'Color', [0.95 0.35 0.35 0.65], 'LineWidth', 0.9);
    yline(axU,   40, ':',  'Color', [0.58 0.65 0.75 0.55], 'LineWidth', 0.8);
    yline(axU,  -40, ':',  'Color', [0.58 0.65 0.75 0.55], 'LineWidth', 0.8);
    yline(axU,    0, '-',  'Color', [0.35 0.42 0.52], 'LineWidth', 0.7);
    lnU = plot(axU, NaN, NaN, 'Color', [0.96 0.48 0.28], 'LineWidth', 1.5);
    ylim(axU, [-205 205]);
    xlabel(axU, 'Time (s)', 'Color', C.muted, 'FontSize', 8.5);

    %% Footer status bar
    ftr = uipanel(fig, 'Units', 'normalized', 'Position', [0.012 0.010 0.976 0.034], ...
        'BackgroundColor', C.panel, 'BorderType', 'line', 'HighlightColor', C.border);
    lblStatus = uicontrol(ftr, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [0.012 0.08 0.72 0.84], 'HorizontalAlignment', 'left', ...
        'String', 'Ready. Select controller & source, then press Start.', ...
        'FontSize', 8.5, 'ForegroundColor', C.text, 'BackgroundColor', C.panel);
    uicontrol(ftr, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [0.735 0.08 0.255 0.84], 'HorizontalAlignment', 'right', ...
        'String', 'Closing window does not stop the ESP32.', ...
        'FontSize', 8.1, 'ForegroundColor', C.muted, 'BackgroundColor', C.panel);

    %% Periodic UI / acquisition timer (20 Hz smooth, drop if busy)
    S.timer = timer('ExecutionMode', 'fixedRate', 'Period', 0.05, ...
        'BusyMode', 'drop', 'TimerFcn', @on_tick, 'Name', 'FurutaTwinDashTimer');

    % Do not inspect a loaded model when launching an offline source.
    if isempty(modeArg), sync_ctrl_from_model(true); end
    update_ctrl_buttons();
    render_frame(0, pi, 0, 0, 0, 0);

    % Expose clean API hooks for scripting/testing
    fig.UserData = struct( ...
        'selectController', @(idx) on_ctrl_select(idx, true), ...
        'start',            @on_start, ...
        'stop',             @on_stop, ...
        'push',             @on_push, ...
        'tick',             @on_tick, ...
        'loadCSV',          @load_csv_file, ...
        'setSource',        @set_source_by_name, ...
        'getState',         @get_state);

    % Optional startup argument
    if strcmpi(modeArg, 'demo')
        set_source_by_name('demo'); on_start();
    elseif strcmpi(modeArg, 'cad')
        set_source_by_name('replay');
        if load_csv_file(fullfile(fileparts(mfilename('fullpath')),'Simscape_PID_15deg.csv'))
            on_start();
        end
    elseif strcmpi(modeArg, 'replay')
        set_source_by_name('replay');
        if on_load_csv(), on_start(); end
    elseif strcmpi(modeArg, 'live')
        set_source_by_name('live'); on_start();
    elseif strcmpi(modeArg, 'udp')
        set_source_by_name('udp'); on_start();
    end

    %% ======================== CALLBACKS ========================
    function set_source_by_name(name)
        modes = {'live', 'replay', 'demo', 'udp'};
        idx = find(strcmpi(modes, name), 1);
        if isempty(idx), error('Unknown source: %s', name); end
        set(srcPop, 'Value', idx);
        on_source_change();
    end

    function on_source_change(~, ~)
        stop_active();
        idx = get(srcPop, 'Value');
        modes = {'live', 'replay', 'demo', 'udp'};
        S.source = modes{idx};
        reset_buffers();
        update_ctrl_buttons();
        switch S.source
            case 'live'
                set_sync('WAITING', C.muted);
                set_status('Source: Live Monitor & Tune (SDI — 50 Hz FurutaLive). Press Start, then run Monitor & Tune.');
                sync_ctrl_from_model(true);
            case 'replay'
                set_sync('REPLAY IDLE', C.muted);
                set_status('Source: CSV Replay. Click Load CSV (or Start to browse), plays at 1.0x real time.');
            case 'demo'
                set_sync('DEMO IDLE', C.muted);
                set_status('Source: Built-in 500 Hz 3-Controller Demo (LQR / PP / Single PID + bumpless switch).');
            case 'udp'
                set_sync('UDP IDLE', C.muted);
                set_status('Source: Live UDP port 5005 expecting 6 doubles [t, arm_rad, pend_rad, u_Nm, pwm, mode].');
        end
    end

    function on_ctrl_select(idx, pushToModel)
        if ~isscalar(idx) || ~ismember(idx,1:3), return; end
        if ismember(S.source,{'replay','udp'})
            set_status('This source is read-only. Select Live or Demo to change controller.');
            return;
        end
        if pushToModel && strcmp(S.source,'live')
            [m,active,blk,~,issue] = live_selector();
            if ~isempty(issue), mark_unavailable(issue); return; end
            try
                set_param(blk,'Value',num2str(idx));
                assert(str2double(get_param(blk,'Value')) == idx,'Selector readback failed.');
            catch ME
                mark_unavailable(sprintf('Selection failed on %s. %s',m,ME.message));
                return;
            end
            S.ctrl_ready=true;
            if active, label='running model'; else, label='stopped model'; end
            set_status(sprintf('%s selected in %s (%s).',C.ctrl_long{idx},m,label));
        else
            set_status(sprintf('Demo selected %s.',C.ctrl_long{idx}));
        end
        S.ctrl_select = idx;
        S.demo.ctrl_select = idx;
        update_ctrl_buttons();

        % Refresh KPI label immediately if a sample is already shown
        if S.n_pts > 0
            S.last_ui_ctrl = -99;
            render_frame(deg2rad(S.th0_deg(S.n_pts)), deg2rad(S.th1_deg(S.n_pts)), ...
                S.u_nm(S.n_pts), S.pwm(S.n_pts), S.mode(S.n_pts), S.t(S.n_pts));
        end
    end

    function [m,active] = select_model()
        % The reader and writer always target the same project model.
        % A running CAD model takes precedence over an idle ESP32 model.
        m = ''; active = false;
        candidates = {'Furuta_Hold_PID_ESP32','Furuta_Hold_PID'};
        for j = 1:numel(candidates)
            name = candidates{j};
            if ~bdIsLoaded(name), continue; end
            if ismember(get_param(name,'SimulationStatus'),{'running','external','paused'})
                m = name; active = true; return;
            end
            if isempty(m), m = name; end
        end
    end

    function [m,active,blk,v,issue] = live_selector()
        m=''; active=false; blk=-1; v=NaN; issue='';
        try
            [m,active]=select_model();
            if isempty(m)
                issue='Open the ESP32 model with Run_Furuta(''live'').'; return;
            end
            blk=getSimulinkBlockHandle([m '/Ctrl_Select']);
            if blk == -1
                issue=sprintf('%s has no Ctrl_Select. Stop Monitor & Tune, then run Run_Furuta(''recover'').',m);
                return;
            end
            fn=get_param(m,'FileName');
            if ~strcmpi(fn,fullfile(projectDir,'Model',[m '.slx']))
                issue=['Different project copy loaded. Close it and use Run_Furuta(''live'').']; return;
            end
            v=str2double(get_param(blk,'Value'));
            if ~strcmp(get_param(blk,'BlockType'),'Constant') || ~ismember(v,1:3)
                issue='Ctrl_Select must be a Constant with value 1, 2 or 3.';
            end
        catch ME
            issue=['Model unavailable. ' ME.message];
        end
    end

    function mark_unavailable(issue)
        if S.ctrl_ready
            S.ctrl_ready=false;
            update_ctrl_buttons();
        end
        set_sync('SELECTOR UNAVAILABLE',C.st_err);
        set_status(issue);
    end

    function sync_ctrl_from_model(force)
        if ~strcmp(S.source,'live'), return; end
        if ~force && toc(S.last_poll_tic) < 0.5, return; end
        S.last_poll_tic = tic;
        [~,~,~,v,issue]=live_selector();
        if ~isempty(issue), mark_unavailable(issue); return; end
        if ~S.ctrl_ready || v ~= S.ctrl_select
            S.ctrl_ready=true;
            S.ctrl_select = v;
            update_ctrl_buttons();
        end
    end

    function update_ctrl_buttons()
        for k = 1:3
            if ~isgraphics(btnCtrl(k)), continue; end
            if ismember(S.source,{'replay','udp'}) || (strcmp(S.source,'live') && ~S.ctrl_ready)
                set(btnCtrl(k),'Enable','off','BackgroundColor',C.btn_off,'ForegroundColor',C.muted);
                continue;
            end
            set(btnCtrl(k),'Enable','on');
            if k == S.ctrl_select
                set(btnCtrl(k), 'BackgroundColor', C.ctrl_col{k}, 'ForegroundColor', [1 1 1]);
            else
                set(btnCtrl(k), 'BackgroundColor', C.btn_off, 'ForegroundColor', C.muted);
            end
        end
    end

    function on_start(~, ~)
        if S.running, return; end
        reset_buffers();
        ylim(axTh1,[-195 195]);
        switch S.source
            case 'live'
                S.sdi_run_id = [];
                S.sdi_mdl = '';
                S.sdi_live_sig = [];
                S.sdi_is_live17 = false;
                S.last_board_t = -inf;
                S.last_fresh_tic = tic;
                set_sync('WAITING', C.muted);
                set_status('Waiting — start Monitor & Tune on Furuta_Hold_PID_ESP32 (logs 50 Hz FurutaLive).');
                sync_ctrl_from_model(true);
            case 'replay'
                if isempty(S.rep)
                    if ~on_load_csv(), return; end
                end
                if max(abs(S.rep.th1_deg)) < 40, ylim(axTh1,[-45 45]); end
                S.rep_t0 = tic;
                S.rep_last_t = -inf;
                set_sync('REPLAY 1.0x', C.accent);
                set_status(sprintf('Replaying: %s (%d samples at 1.0x real time)', S.rep.name, numel(S.rep.t)));
            case 'demo'
                S.demo = init_demo(S.ctrl_select);
                S.demo_t0 = tic;
                S.demo_decim = 0;
                set_sync('DEMO 1.0x', C.st_bal);
                set_status(sprintf('Running 500 Hz Demo [%s] — click LQR / Pole Placement / PID to switch live!', C.ctrl_long{S.ctrl_select}));
            case 'udp'
                if ~open_udp(), return; end
                set_sync('UDP :5005', C.accent);
                set_status('Listening on UDP port 5005...');
        end
        S.running = true;
        set(btnStart, 'String', 'Running', 'BackgroundColor', [0.16 0.44 0.68]);
        if strcmp(S.timer.Running, 'off'), start(S.timer); end
    end

    function on_stop(~, ~)
        stop_active();
        set_sync('STOPPED', C.muted);
        set_status('Stopped.');
    end

    function stop_active()
        S.running = false;
        if ~isempty(S.timer) && isvalid(S.timer) && strcmp(S.timer.Running, 'on')
            stop(S.timer);
        end
        if ~isempty(S.udp)
            try delete(S.udp); catch, end
            S.udp = [];
        end
        if isgraphics(btnStart)
            set(btnStart, 'String', 'Start', 'BackgroundColor', [0.14 0.56 0.35]);
        end
    end

    function on_push(~, ~)
        if strcmp(S.source, 'demo') && S.running
            S.demo.push_steps = 30; % 60 ms disturbance pulse
            set_status('Demo disturbance impulse applied (+0.030 N·m for 60 ms)!');
        else
            set_status('Push! applies in Demo mode (on real hardware, tap the pendulum lightly).');
        end
    end

    function on_reset_cam(~, ~)
        view(ax3, [38, 22]);
        ax3.CameraViewAngle=startViewAngle;
    end

    function ok = on_load_csv(~, ~)
        ok = false;
        def_dir = fileparts(mfilename('fullpath'));
        if ~isfolder(def_dir), def_dir = pwd; end
        [fn, fp] = uigetfile({'*.csv', 'Furuta CSV recordings (*.csv)'}, 'Select Recording to Replay', def_dir);
        if isequal(fn, 0), return; end
        ok = load_csv_file(fullfile(fp, fn));
    end

    function ok = load_csv_file(full)
        ok = false;
        [~, fn, ext] = fileparts(full); fn = [fn ext];
        try
            T = readtable(full);
            vn = T.Properties.VariableNames;
            rep = struct('name', fn, 't', [], 'th0_deg', [], 'th1_deg', [], ...
                         'u_nm', [], 'pwm', [], 'mode', [], 'entries', [], 'max_hold_s', []);
            if ismember('timer_s', vn), rep.t = double(T.timer_s(:));
            elseif ismember('time_s', vn), rep.t = double(T.time_s(:));
            elseif ismember('host_s', vn), rep.t = double(T.host_s(:));
            else, error('CSV needs timer_s, time_s, or host_s column.'); end
            % Keep final monotonic segment if board timer reset
            q = find(diff(rep.t) < 0, 1, 'last');
            if ~isempty(q)
                T = T((q+1):end, :);
                rep.t = rep.t((q+1):end);
            end
            rep.t = rep.t - rep.t(1);

            if ismember('arm_deg', vn), rep.th0_deg = double(T.arm_deg(:));
            elseif ismember('arm_rad', vn), rep.th0_deg = rad2deg(double(T.arm_rad(:)));
            else, rep.th0_deg = zeros(size(rep.t)); end

            if ismember('pend_deg', vn), rep.th1_deg = wrap_deg(double(T.pend_deg(:)));
            elseif ismember('pend_rad', vn), rep.th1_deg = rad2deg(wrap_rad(double(T.pend_rad(:))));
            else, error('CSV needs pend_deg or pend_rad column.'); end

            if ismember('pwm', vn), rep.pwm = double(T.pwm(:));
            elseif ismember('signed_pwm', vn), rep.pwm = double(T.signed_pwm(:));
            else, rep.pwm = zeros(size(rep.t)); end

            if ismember('arm_rad_s', vn), arm_w = double(T.arm_rad_s(:));
            else, arm_w = zeros(size(rep.t)); end

            if ismember('tau_requested_Nm', vn)
                rep.u_nm = double(T.tau_requested_Nm(:));
            elseif ismember('selected_Nm', vn)
                rep.u_nm = double(T.selected_Nm(:));
            else
                rep.u_nm = (rep.pwm * (12/255) - k_hw * arm_w) * (k_hw / R_hw);
            end

            if ismember('mode', vn), rep.mode = double(T.mode(:));
            elseif ismember('mode_id', vn), rep.mode = double(T.mode_id(:));
            else, rep.mode = ones(size(rep.t)); end

            if ismember('entries', vn), rep.entries = double(T.entries(:)); end
            if ismember('max_hold_ms', vn), rep.max_hold_s = double(T.max_hold_ms(:)) / 1000; end
            if isempty(rep.entries) || isempty(rep.max_hold_s)
                % Count full-resolution intervals once, before plot decimation.
                bal=rep.mode==2;
                rep.entries=cumsum(diff([false;bal])>0);
                elapsed=cumsum([0;diff(rep.t).*double(bal(1:end-1))]);
                startTimes=elapsed;
                startTimes(bal) = 0;
                rep.max_hold_s=cummax(elapsed-cummax(startTimes));
            end

            stop_active();
            reset_buffers();
            S.rep = rep;
            set(srcPop, 'Value', 2);
            S.source = 'replay';
            update_ctrl_buttons();
            set_sync('REPLAY READY', C.accent);
            set_status(sprintf('Loaded %s (%d rows, %.2f s). Press Start to replay.', fn, numel(rep.t), rep.t(end)));
            ok = true;
        catch ME
            set_status(['CSV error: ' ME.message]);
        end
    end

    %% ======================== TIMER LOOP ========================
    function on_tick(~, ~)
        if ~S.running || ~isgraphics(fig), return; end
        tStart = tic;
        try
            switch S.source
                case 'live',   tick_sdi();
                case 'replay', tick_replay();
                case 'demo',   tick_demo();
                case 'udp',    tick_udp();
            end
            ms = toc(tStart) * 1000;
            if S.avg_ms == 0, S.avg_ms = ms; else, S.avg_ms = 0.85*S.avg_ms + 0.15*ms; end
            S.tick_count = S.tick_count + 1;
        catch ME
            if strcmp(S.source,'live'), S.sdi_live_sig = []; end
            set_sync('READ ERROR',C.st_err);
            set_status(['Stream notice: ' ME.message]);
        end
    end

    %% -------------------- Fast 50 Hz FurutaLive SDI --------------------
    function tick_sdi()
        % Only attach to an ACTIVELY running model (never latch onto stale completed runs!)
        [activeMdl,active] = select_model();
        sync_ctrl_from_model(false);
        if ~S.ctrl_ready, return; end
        if ~active
            if ~isempty(S.sdi_run_id)
                S.sdi_run_id = [];
                S.sdi_mdl = '';
                S.sdi_live_sig = [];
                S.sdi_is_live17 = false;
            end
            set_sync('WAITING', C.muted);
            set_status('WAITING — Monitor & Tune uses Furuta_Hold_PID_ESP32 only. For CAD replay use Run_Furuta(''cad'').');
            return;
        end

        rr = Simulink.sdi.getCurrentSimulationRun(activeMdl);
        if isempty(rr) || rr.SignalCount < 1
            set_sync('CONNECTING', C.st_swing);
            set_status(sprintf('Connected to %s — waiting for FurutaLive stream...', activeMdl));
            return;
        end

        % Cache signal handle once per run ID
        if isempty(S.sdi_run_id) || S.sdi_run_id ~= rr.ID || isempty(S.sdi_live_sig)
            reset_buffers();
            S.sdi_run_id = rr.ID;
            S.points = -1;
            sync_ctrl_from_model(true);
            S.sdi_mdl = activeMdl;
            S.last_board_t = -inf;
            S.last_fresh_tic = tic;
            S.sdi_live_sig = [];
            S.sdi_is_live17 = false;
            S.sdi_fb_sigs = struct('pend', [], 'arm', [], 'arm_w', [], 'pwm', [], 'mode', []);

            for j = 1:rr.SignalCount
                z = getSignalByIndex(rr, j);
                nm = z.Name;
                if strcmp(nm, 'FurutaLive')
                    S.sdi_live_sig = z;
                    S.sdi_is_live17 = true;
                    break;
                end
            end
            % Fast tail-only fallback if model lacks FurutaLive
            if ~S.sdi_is_live17
                for j = 1:rr.SignalCount
                    z = getSignalByIndex(rr, j);
                    nm = z.Name;
                    if strcmp(nm, 'pend_rad'), S.sdi_fb_sigs.pend = z;
                    elseif strcmp(nm, 'arm_rad'), S.sdi_fb_sigs.arm = z;
                    elseif strcmp(nm, 'arm_rad_s'), S.sdi_fb_sigs.arm_w = z;
                    elseif strcmp(nm, 'signed_pwm'), S.sdi_fb_sigs.pwm = z;
                    elseif strcmp(nm, 'mode_id'), S.sdi_fb_sigs.mode = z;
                    end
                end
                if ~isempty(S.sdi_fb_sigs.pend)
                    S.sdi_live_sig = S.sdi_fb_sigs.pend;
                end
            end
            if isempty(S.sdi_live_sig)
                set_sync('NO STREAM',C.st_err);
                set_status('Waiting for the logged FurutaLive signal.');
                return;
            end
        end

        if S.sdi_is_live17
            % Avoid reloading an unchanged history while XCP is between
            % bursts. Probe periodically even when the run buffer is full.
            if isprop(S.sdi_live_sig,'NumPoints')
                points = S.sdi_live_sig.NumPoints;
                if isequal(points,S.points) && toc(S.read_tic) < 0.25, return; end
                S.points = points;
            end
            S.read_tic = tic;
            y = S.sdi_live_sig.Values;
            if ~isa(y, 'timeseries') || isempty(y.Time), return; end
            n = numel(y.Time);
            rawD = y.Data;
            if numel(rawD) ~= 17 * n
                set_sync('FORMAT ERROR',C.st_err);
                set_status('Expected 17 channels in FurutaLive. Check the active model and firmware.');
                return;
            end
            i0 = max(1, n - S.max_pts + 1);
            m = n - i0 + 1;
            if ndims(rawD) == 3
                if size(rawD, 3) == n
                    d = double(reshape(rawD(:, :, i0:n), 17, m).');
                else
                    d = double(reshape(rawD(i0:n, :, :), m, 17));
                end
            elseif y.IsTimeFirst && size(rawD, 1) == n
                d = double(rawD(i0:n, :));
            else
                d = double(rawD(:, i0:n).');
            end
            % Keep only valid, final monotonic segment
            ok = all(isfinite(d(:,1:9)),2) & d(:,1) > 0 & ismember(d(:,2), 0:3);
            if ~any(ok), set_sync('WAITING FOR DATA',C.st_swing); return; end
            d = d(ok, :);
            q = find(diff(d(:,1)) < 0, 1, 'last');
            if ~isempty(q), d = d((q+1):end, :); end
            if isempty(d), return; end

            lastT = d(end, 1);
            if lastT == S.last_board_t
                if toc(S.last_fresh_tic) > 1.5
                    set_sync('STALE (board paused)', C.st_err);
                end
                return;
            end
            S.last_board_t = lastT;
            S.last_fresh_tic = tic;

            t_v     = d(:, 1);
            mode_v  = d(:, 2);
            th1_v   = wrap_deg(d(:, 3));
            th0_v   = d(:, 5);
            arm_w_v = d(:, 6);
            pwm_v   = d(:, 7);
            u_v     = (pwm_v * (12/255) - k_hw * arm_w_v) * (k_hw / R_hw);

            % Exact board-side 500 Hz catch counters
            S.entries   = round(d(end, 8));
            S.longest_s = d(end, 9) / 1000;

            % Estimate live packet rate
            hz = 0;
            if numel(t_v) >= 2 && (t_v(end) - t_v(1)) > 0.05
                hz = (numel(t_v) - 1) / (t_v(end) - t_v(1));
            end
            set_sync(sprintf('LIVE %.0f Hz · %.0f ms', hz, S.avg_ms), C.st_bal);
            draw_window(t_v, th0_v, th1_v, u_v, pwm_v, mode_v);
            set_status(sprintf('LIVE SDI (%s): t = %.2f s  |  %s  |  %d pts', activeMdl, lastT, C.ctrl_long{S.ctrl_select}, numel(t_v)));
        else
            % Fast tail-only fallback (no unique, no interp1)
            yp = S.sdi_fb_sigs.pend.Values;
            if ~isa(yp, 'timeseries') || isempty(yp.Time), return; end
            n = numel(yp.Time);
            lastT = double(yp.Time(end));
            if lastT == S.last_board_t
                if toc(S.last_fresh_tic) > 1.5, set_sync('STALE (board paused)', C.st_err); end
                return;
            end
            S.last_board_t = lastT;
            S.last_fresh_tic = tic;
            i0 = max(1, n - S.max_pts + 1);
            t_v = double(yp.Time(i0:n)); t_v = t_v(:);
            th1_v = rad2deg(wrap_rad(double(yp.Data(i0:n)))); th1_v = th1_v(:);
            th0_v = tail_vec(S.sdi_fb_sigs.arm, numel(t_v), 0, true);
            aw_v  = tail_vec(S.sdi_fb_sigs.arm_w, numel(t_v), 0, false);
            pwm_v = tail_vec(S.sdi_fb_sigs.pwm, numel(t_v), 0, false);
            m_v   = round(tail_vec(S.sdi_fb_sigs.mode, numel(t_v), 1, false));
            u_v   = (pwm_v * (12/255) - k_hw * aw_v) * (k_hw / R_hw);
            update_host_counters(t_v, m_v);
            set_sync(sprintf('LIVE (fallback) · %.0f ms', S.avg_ms), C.st_swing);
            draw_window(t_v, th0_v, th1_v, u_v, pwm_v, m_v);
            set_status(sprintf('LIVE SDI (%s fallback): t = %.2f s', activeMdl, lastT));
        end
    end

    %% -------------------- Fast Wall-Clock CSV Replay --------------------
    function tick_replay()
        if isempty(S.rep), return; end
        r = S.rep;
        el = toc(S.rep_t0);
        if el > r.t(end) + 0.05
            last_i = numel(r.t);
            first_i = find(r.t >= r.t(end) - S.win_s, 1, 'first');
            if isempty(first_i), first_i = 1; end
            idx = slice_idx(first_i, last_i, S.max_pts);
            if ~isempty(r.entries), S.entries = round(r.entries(last_i)); end
            if ~isempty(r.max_hold_s), S.longest_s = r.max_hold_s(last_i); end
            draw_window(r.t(idx), r.th0_deg(idx), r.th1_deg(idx), r.u_nm(idx), r.pwm(idx), r.mode(idx));
            stop_active();
            set_sync('REPLAY DONE', C.muted);
            set_status(sprintf('Replay finished (%s, %.2f s). Press Start to replay again.', r.name, r.t(end)));
            return;
        end
        last_i = find(r.t <= el, 1, 'last');
        if isempty(last_i) || r.t(last_i) == S.rep_last_t, return; end
        S.rep_last_t = r.t(last_i);
        first_i = find(r.t >= r.t(last_i) - S.win_s, 1, 'first');
        if isempty(first_i), first_i = 1; end
        idx = slice_idx(first_i, last_i, S.max_pts);
        if ~isempty(r.entries)
            S.entries = round(r.entries(last_i));
            S.longest_s = r.max_hold_s(last_i);
        else
            update_host_counters(r.t(1:last_i), r.mode(1:last_i));
        end
        set_sync(sprintf('REPLAY 1.0x · %.0f ms', S.avg_ms), C.accent);
        draw_window(r.t(idx), r.th0_deg(idx), r.th1_deg(idx), r.u_nm(idx), r.pwm(idx), r.mode(idx));
        set_status(sprintf('REPLAY: %s  |  t = %.2f / %.2f s', r.name, r.t(last_i), r.t(end)));
    end

    %% -------------------- Wall-Clock 500 Hz 3-Controller Demo --------------------
    function tick_demo()
        if isempty(S.demo_t0), S.demo_t0 = tic; end
        dt_wall = toc(S.demo_t0) - S.demo.t;
        if dt_wall <= 0, return; end
        % Catch up after dropped frames without skipping physics steps.
        n_ticks = min(200, max(1, round(dt_wall / 0.002)));
        for k = 1:n_ticks
            [S.demo, s] = step_demo(S.demo);
            if s.mode == 2
                if S.prev_mode ~= 2, S.entries = S.entries + 1; end
                S.run_len = S.run_len + 0.002;
                if S.run_len > S.longest_s, S.longest_s = S.run_len; end
            else
                S.run_len = 0;
            end
            S.prev_mode = s.mode;
            S.demo_decim = S.demo_decim + 1;
            if S.demo_decim >= 10   % 50 Hz display buffer
                S.demo_decim = 0;
                push_sample(s.t, s.th0_deg, s.th1_deg, s.u_nm, s.pwm, s.mode);
            end
        end
        if S.n_pts > 0
            elapsed=toc(S.demo_t0);
            if elapsed-S.demo.t > 0.15
                set_sync(sprintf('DEMO · %.2f s behind',elapsed-S.demo.t),C.st_swing);
            else
                set_sync(sprintf('DEMO %.1fx · %.0f ms',S.demo.t/elapsed,S.avg_ms),C.st_bal);
            end
            draw_window(S.t(1:S.n_pts), S.th0_deg(1:S.n_pts), S.th1_deg(1:S.n_pts), ...
                        S.u_nm(1:S.n_pts), S.pwm(1:S.n_pts), S.mode(1:S.n_pts));
            set_status(sprintf('DEMO 500 Hz [%s]: t = %.2f s  |  θ1 = %+.2f°  |  θ0 = %+.1f°', ...
                C.ctrl_long{S.ctrl_select}, S.t(S.n_pts), S.th1_deg(S.n_pts), S.th0_deg(S.n_pts)));
        end
    end

    %% -------------------- UDP Port 5005 --------------------
    function ok = open_udp()
        ok = false;
        try
            S.udp = udpport('datagram', 'LocalPort', 5005);
            ok = true;
        catch ME
            set_status(['UDP unavailable (needs Instrument Control Toolbox / free port 5005): ' ME.message]);
        end
    end

    function tick_udp()
        if isempty(S.udp) || S.udp.NumDatagramsAvailable == 0, return; end
        cnt = min(S.udp.NumDatagramsAvailable, 40);
        got = false;
        for i = 1:cnt
            dg = read(S.udp, 1, 'double');
            d = double(dg.Data(:));
            if numel(d) >= 6
                m_val = round(d(6));
                if m_val == 2
                    if S.prev_mode ~= 2, S.entries = S.entries + 1; end
                    if S.n_pts > 0
                        dt = max(0, min(0.5, d(1) - S.t(S.n_pts)));
                        S.run_len = S.run_len + dt;
                        if S.run_len > S.longest_s, S.longest_s = S.run_len; end
                    end
                else
                    S.run_len = 0;
                end
                S.prev_mode = m_val;
                push_sample(d(1), rad2deg(d(2)), rad2deg(wrap_rad(d(3))), d(4), d(5), m_val);
                got = true;
            end
        end
        if got
            set_sync(sprintf('UDP :5005 · %.0f ms', S.avg_ms), C.accent);
            draw_window(S.t(1:S.n_pts), S.th0_deg(1:S.n_pts), S.th1_deg(1:S.n_pts), ...
                        S.u_nm(1:S.n_pts), S.pwm(1:S.n_pts), S.mode(1:S.n_pts));
            set_status(sprintf('LIVE UDP :5005  |  t = %.2f s  |  %d pts', S.t(S.n_pts), S.n_pts));
        end
    end

    %% ======================== BUFFER & FAST RENDER ========================
    function reset_buffers()
        S.n_pts = 0;
        S.t(:) = 0; S.th0_deg(:) = 0; S.th1_deg(:) = 0;
        S.u_nm(:) = 0; S.pwm(:) = 0; S.mode(:) = 0;
        S.entries = 0; S.run_len = 0; S.longest_s = 0; S.prev_mode = 0;
        S.last_ui_mode = -99; S.last_ui_ctrl = -99;
        set(lnTh1, 'XData', NaN, 'YData', NaN);
        set(lnTh0, 'XData', NaN, 'YData', NaN);
        set(lnU,   'XData', NaN, 'YData', NaN);
    end

    function push_sample(t, th0, th1, u, pwm, m)
        if S.n_pts < S.max_pts
            S.n_pts = S.n_pts + 1;
            idx = S.n_pts;
        else
            S.t(1:end-1)       = S.t(2:end);
            S.th0_deg(1:end-1) = S.th0_deg(2:end);
            S.th1_deg(1:end-1) = S.th1_deg(2:end);
            S.u_nm(1:end-1)    = S.u_nm(2:end);
            S.pwm(1:end-1)     = S.pwm(2:end);
            S.mode(1:end-1)    = S.mode(2:end);
            idx = S.max_pts;
        end
        S.t(idx) = t; S.th0_deg(idx) = th0; S.th1_deg(idx) = th1;
        S.u_nm(idx) = u; S.pwm(idx) = pwm; S.mode(idx) = m;
    end

    function update_host_counters(t_v, m_v)
        if isempty(t_v), return; end
        inB = (m_v == 2);
        S.entries = sum(diff([0; inB(:)]) == 1);
        if any(inB)
            dt = [0; max(0, min(0.5, diff(t_v(:))))];
            longest = 0; cur = 0;
            for ii = 1:numel(inB)
                if inB(ii), cur = cur + dt(ii); if cur > longest, longest = cur; end
                else, cur = 0; end
            end
            S.longest_s = longest;
        else
            S.longest_s = 0;
        end
    end

    function draw_window(t_v, th0_v, th1_v, u_v, pwm_v, mode_v)
        if isempty(t_v), return; end
        % Keep getState and immediate selector refresh on the displayed frame.
        if ismember(S.source,{'live','replay'})
            n = min(numel(t_v),S.max_pts);
            ix = numel(t_v)-n+1:numel(t_v);
            S.n_pts=n;
            S.t(1:n)=t_v(ix); S.th0_deg(1:n)=th0_v(ix); S.th1_deg(1:n)=th1_v(ix);
            S.u_nm(1:n)=u_v(ix); S.pwm(1:n)=pwm_v(ix); S.mode(1:n)=mode_v(ix);
        end
        % Update 3D Digital Twin & KPIs directly to newest sample (zero backlog)
        render_frame(deg2rad(th0_v(end)), deg2rad(th1_v(end)), ...
            u_v(end), pwm_v(end), mode_v(end), t_v(end));

        % Update rolling 12 s plots
        tmax = t_v(end);
        tmin = max(0, tmax - S.win_s);
        mask = t_v >= tmin;
        set(lnTh1, 'XData', t_v(mask), 'YData', th1_v(mask));
        set(lnTh0, 'XData', t_v(mask), 'YData', th0_v(mask));
        set(lnU,   'XData', t_v(mask), 'YData', pwm_v(mask));
        span=S.win_s;
        if strcmp(S.source,'replay'), span=min(span,max(0.1,S.rep.t(end))); end
        xl = [tmin, max(tmin + span, tmax + 0.05)];
        set(axTh1, 'XLim', xl);
        set(axTh0, 'XLim', xl);
        set(axU,   'XLim', xl);
        drawnow limitrate nocallbacks;
    end

    function render_frame(th0_r, th1_r, u_val, pwm_val, mode_val, t_val)
        % Both Simscape revolutes rotate about local Z, in radians.
        set(twin.arm,'Matrix',twin.J1*makehgtform('zrotate',th0_r));
        set(twin.pend,'Matrix',twin.J2*makehgtform('zrotate',th1_r));
        % Live torque direction arc
        frac = max(-1, min(1, pwm_val / 195));
        if abs(frac) > 0.04
            aa = linspace(0, frac * 1.4, 12);
            set(torq_arc, 'XData', 0.030*cos(aa), 'YData', 0.030*sin(aa), ...
                'ZData', (twin.J2(3,4) + 0.020)*ones(size(aa)));
        else
            set(torq_arc, 'XData', NaN, 'YData', NaN, 'ZData', NaN);
        end

        % State name & colors — only touch graphics colors when state or controller changes!
        mr = round(mode_val);
        switch mr
            case 0, st_name = 'ZEROING';  st_col = C.st_zero;
            case 1, st_name = 'SWING-UP'; st_col = C.st_swing;
            case 2
                st_name = 'BALANCE';
                if ismember(S.source,{'live','demo'}), st_name = ['BAL · ' C.ctrl_short{S.ctrl_select}]; end
                st_col  = C.st_bal;
            otherwise, st_name = 'ZERO FAULT'; st_col = C.st_err;
        end
        if mr ~= S.last_ui_mode || S.ctrl_select ~= S.last_ui_ctrl
            S.last_ui_mode = mr;
            S.last_ui_ctrl = S.ctrl_select;
            set(kpiStateBg,  'BackgroundColor', st_col);
            set(kpiStateLbl, 'BackgroundColor', st_col, 'ForegroundColor', [0.08 0.10 0.14]);
            set(kpiStateTxt, 'String', st_name, 'BackgroundColor', st_col, 'ForegroundColor', [0.05 0.06 0.08]);
        end

        th1_d = rad2deg(th1_r);
        th0_d = rad2deg(th0_r);
        set(kpiTh1,  'String', sprintf('%+.2f°', th1_d));
        set(kpiTh0,  'String', sprintf('%+.1f°', th0_d));
        set(kpiU,    'String', sprintf('%+.3f N·m', u_val));
        set(kpiPwm,  'String', sprintf('%+.0f', pwm_val));
        set(kpiHold, 'String', sprintf('%.2f s (%d)', S.longest_s, S.entries));
        set(lblTwinInfo, 'String', sprintf( ...
            't = %.2f s   |   %s   |   θ1 = %+.2f deg   |   θ0 = %+.1f deg   |   u = %+.3f N·m   |   PWM = %+.0f', ...
            t_val, st_name, th1_d, th0_d, u_val, pwm_val));
    end

    function set_sync(txt, col)
        if ~isgraphics(lblSync), return; end
        if ~strcmp(txt, S.last_sync_txt)
            S.last_sync_txt = txt;
            set(lblSync, 'String', ['SYNC: ' txt], 'ForegroundColor', col);
        end
    end

    function set_status(msg)
        if isgraphics(lblStatus), set(lblStatus, 'String', msg); end
    end

    function st = get_state()
        last_m = 0; last_th1 = 180; last_th0 = 0; last_t = 0; last_pwm = 0;
        if S.n_pts > 0
            last_t   = S.t(S.n_pts);
            last_th0 = S.th0_deg(S.n_pts);
            last_th1 = S.th1_deg(S.n_pts);
            last_pwm = S.pwm(S.n_pts);
            last_m   = S.mode(S.n_pts);
        end
        st = struct('running', S.running, 'source', S.source, 'ctrl_select', S.ctrl_select, ...
                    't', last_t, 'th0_deg', last_th0, 'th1_deg', last_th1, ...
                    'pwm', last_pwm, 'mode', last_m, 'entries', S.entries, ...
                    'longest_s', S.longest_s, 'avg_ms', S.avg_ms, ...
                    'n_pts', S.n_pts, 'sdi_is_live17', S.sdi_is_live17, ...
                    'sync', S.last_sync_txt);
    end

    function on_close(~, ~)
        stop_active();
        if ~isempty(S.timer) && isvalid(S.timer), delete(S.timer); end
    end

    %% ======================== HELPERS ========================
    function [p, vtxt, ttxt] = make_kpi(parent, pos, titleStr, initStr, bg)
        p = uipanel(parent, 'Units', 'normalized', 'Position', pos, ...
            'BackgroundColor', bg, 'BorderType', 'line', 'HighlightColor', C.border);
        ttxt = uicontrol(p, 'Style', 'text', 'Units', 'normalized', ...
            'Position', [0.05 0.56 0.90 0.36], 'String', titleStr, ...
            'FontSize', 7.2, 'FontWeight', 'bold', 'ForegroundColor', [0.75 0.80 0.88], ...
            'BackgroundColor', bg, 'HorizontalAlignment', 'center');
        vtxt = uicontrol(p, 'Style', 'text', 'Units', 'normalized', ...
            'Position', [0.04 0.10 0.92 0.48], 'String', initStr, ...
            'FontSize', 11.4, 'FontWeight', 'bold', 'ForegroundColor', C.text, ...
            'BackgroundColor', bg, 'HorizontalAlignment', 'center');
    end
end

function ax = make_plot_axes(parent, pos, ylbl, C)
    ax = axes('Parent', parent, 'Units', 'normalized', 'Position', pos, ...
        'Color', [0.055 0.070 0.095], 'XColor', C.muted, 'YColor', C.muted, ...
        'GridColor', [0.22 0.28 0.36], 'GridAlpha', 0.40, 'FontSize', 8);
    hold(ax, 'on'); grid(ax, 'on');
    ylabel(ax, ylbl, 'Color', C.text, 'FontSize', 8.3);
end

function y = wrap_rad(x), y = atan2(sin(x), cos(x)); end
function y = wrap_deg(x), y = rad2deg(atan2(sin(deg2rad(x)), cos(deg2rad(x)))); end

function idx = slice_idx(i0, i1, maxPts)
    n = i1 - i0 + 1;
    if n <= maxPts
        idx = i0:i1;
    else
        idx = unique(round(linspace(i0, i1, maxPts)));
    end
end

function v = tail_vec(sig, m, defaultVal, toDeg)
    v = defaultVal * ones(m, 1);
    if isempty(sig), return; end
    ts = sig.Values;
    if ~isa(ts, 'timeseries') || isempty(ts.Time), return; end
    dd = double(ts.Data(:));
    k = min(m, numel(dd));
    v(end-k+1:end) = dd(end-k+1:end);
    if toDeg, v = rad2deg(v); end
end

%% ======================== BUILT-IN 500 Hz 3-CONTROLLER DEMO ========================
function d = init_demo(ctrl_select)
    % Pull tuned gains from base workspace if Tune_Furuta_Controllers.m was run
    K_hil  = get_base('K_hil',  [1.2603996896167193, 0.10074158173765396, -0.017439676271586102, -0.048135133355894304]);
    K_pp   = get_base('K_pp',   [1.519316002, 0.156590927, -0.050729845, -0.052823285]);
    P_pid  = get_base('P_pid',  2.5);
    I_pid  = get_base('I_pid',  10.0);
    D_pid  = get_base('D_pid',  0.15);
    N_pid  = get_base('N_pid',  35.0);

    d = struct('t', 0, 'x', [pi; 0; 0; 0], 'mode', 1, 'prev_mode', 1, ...
        'ctrl_select', ctrl_select, 'prev_ctrl', ctrl_select, ...
        'swing_t', 0, 'prior_pwm', 0, 'pid_I', 0, 'pid_F', 0, 'prev_pid_rst', 1, ...
        'fd_a', 0, 'fd_p', 0, 'ap', pi, 'tp', 0, 'ar_x', 0, 'pr_x', 0, ...
        'at_cap', 0, 'age', 0, 'blend', 0, 'hblend', 0, 'trim', 0, 'adj', 0, ...
        'lastA', pi, 'rate6', 0, 'push_steps', 0, ...
        'K_hil', K_hil, 'K_pp', K_pp, 'P_pid', P_pid, 'I_pid', I_pid, ...
        'D_pid', D_pid, 'N_pid', N_pid);
end

function v = get_base(name, fallback)
    if evalin('base', sprintf('exist(''%s'',''var'')', name))
        v = evalin('base', name);
    else
        v = fallback;
    end
end

function [d, s] = step_demo(d)
    Ts = 0.002;
    mr = 0.1022; Lr = 0.062185; Jr = 0.000763398; g = 9.80665;
    alpha_catch = 0.27925268; alpha_drop = 0.59341195;
    k_hw = 12*60/(2*pi*255); R_hw = 14.095;
    k_ph = 12*60/(2*pi*250); Ra_ph = 5.8466;
    ulim = 0.45;

    % Quantized encoders (1500 arm, 1800 pend)
    a_m = round((d.x(1)-pi)*1800/(2*pi))*(2*pi/1800) + pi;
    t_m = round(d.x(3)*1500/(2*pi))*(2*pi/1500);
    a_w = atan2(sin(a_m), cos(a_m));
    ad_raw = atan2(sin(a_m - d.ap), cos(a_m - d.ap)) / Ts;
    td_raw = (t_m - d.tp) / Ts;
    d.ap = a_m; d.tp = t_m;
    d.fd_p = d.fd_p + (Ts/0.07)*(ad_raw - d.fd_p);
    d.fd_a = d.fd_a + (Ts/0.07)*(td_raw - d.fd_a);
    pr = (35/6)*d.fd_p + d.pr_x; d.pr_x = -(34/6)*d.fd_p + (5/6)*pr;
    ar = (35/6)*d.fd_a + d.ar_x; d.ar_x = -(34/6)*d.fd_a + (5/6)*ar;

    % Capture reference with bumpless re-latch on controller switch
    switched = (d.ctrl_select ~= d.prev_ctrl);
    if d.prev_mode ~= 2 || switched
        d.at_cap = t_m; d.age = 0; d.blend = 0; d.hblend = 0;
        d.trim = 0; d.adj = 0; d.lastA = a_w; d.rate6 = pr;
    else
        d.age = min(1500, d.age + 1);
        d.rate6 = d.rate6 + ((a_w - d.lastA) - Ts*d.rate6)/0.006;
        d.lastA = a_w;
        eD = abs(a_w)*180/pi;
        if d.age >= 250,  raw = min(1, max(0, (15-eD)/7));         d.blend  = min(raw, d.blend  + 0.005); end
        if d.age >= 750,  raw = min(d.blend, max(0, (12-eD)/5));   d.hblend = min(raw, d.hblend + 0.004); end
        if d.age >= 1250, raw = min(d.hblend, max(0, (10-eD)/4));  d.trim   = min(raw, d.trim   + 0.004); end
        if d.age >= 1500, d.adj = min(d.trim, d.adj + 0.002); end
    end
    ftrim = d.trim * min(1, max(0, (abs(pr)-1)/2));
    d6 = max(-1.5, min(1.5, d.rate6 - pr));
    th_off = t_m - d.at_cap;
    u1a = min(1, max(0, (450 - abs(th_off)*180/pi)/250));
    x_sched = [a_w; ...
        (1 - 0.3*d.blend - 0.1*d.hblend - 0.08*ftrim)*(0.5*d.adj*d6 + pr); ...
        (1 - 0.2*d.blend - 0.05*d.hblend)*th_off*(0.2*d.adj*u1a + 1); ...
        (1 - 0.05*d.blend - 0.05*ftrim)*ar*(1 - 0.04*d.adj)];

    % Swing up
    PE = mr*g*Lr*(1 + cos(a_w));
    KE = 0.5*Jr*d.fd_p^2;
    T_su = max(-4, min(4, 8*(1.35*2*mr*g*Lr - (KE+PE))*tanh(d.fd_p*cos(a_w) + 1.8*sin(a_w)) - 0.02*ar));

    % Pure Single-Block Discrete PID (Parallel, clamping, internal IC = 0, reset when mode ~= 2)
    err = -a_w;
    pid_rst = (d.prev_mode ~= 2);
    if pid_rst || d.prev_pid_rst
        d.pid_I = 0;
        d.pid_F = 0;
    end
    N_out = (d.D_pid * err - d.pid_F) * d.N_pid;
    u_unsat = d.P_pid * err + d.pid_I + N_out;
    u_pid = max(-ulim, min(ulim, u_unsat));
    dz_u = u_unsat - u_pid;
    if dz_u ~= 0 && (sign(dz_u) == sign(d.I_pid * err))
        I_in = 0;
    else
        I_in = d.I_pid * err;
    end
    d.pid_I = d.pid_I + Ts * I_in;
    d.pid_F = d.pid_F + Ts * N_out;
    d.prev_pid_rst = pid_rst;

    % Select active controller (1=LQR, 2=Pole Placement, 3=Single PID)
    if d.ctrl_select == 1
        u_bal = -d.K_hil * x_sched;
    elseif d.ctrl_select == 2
        u_bal = -d.K_pp * x_sched;
    else
        u_bal = u_pid;
    end

    % Stateflow transitions
    if d.mode == 1
        if abs(a_w) <= alpha_catch && abs(pr) <= 7 && abs(ar) <= 5 && (a_w*pr <= 0 || abs(pr) <= 3)
            d.mode = 2; d.swing_t = 0;
        end
    elseif d.mode == 2 && abs(a_w) >= alpha_drop
        d.mode = 1; d.swing_t = 0;
    end
    if d.mode == 1
        if d.swing_t >= 0.10, tau = T_su; else, tau = 0.09; end
        if abs(a_w) < 30*pi/180 && abs(pr) > 6
            se = abs(pr) - sqrt(9 + 163.28120165772*(1-cos(a_w)));
            bd = max(0, sign(pr)*tau + 0.08*se);
            tau = tau - sign(pr)*min(1, abs(pr)-6)*bd;
        end
        if abs(a_w) < 75*pi/180
            if ar > 4, tau = min(tau, -0.04*(ar-4));
            elseif ar < -4, tau = max(tau, -0.04*(ar+4)); end
        end
        d.swing_t = d.swing_t + Ts;
    else
        tau = u_bal;
    end

    % Actuation/MATLAB Function3 (verbatim)
    raw = (tau/k_hw*R_hw + k_hw*d.fd_a)*255/12;
    goal = max(-195, min(195, raw));
    if abs(tau) < 1e-4 || ~isfinite(raw) || (goal*d.prior_pwm <= 0 && d.prior_pwm ~= 0) || goal == 0
        pwm = 0;
    else
        pwm = d.prior_pwm + max(-50, min(50, goal - d.prior_pwm));
    end
    d.prior_pwm = pwm;
    d.prev_mode = d.mode;
    d.prev_ctrl = d.ctrl_select;

    % Physical plant (4-substep RK4)
    if abs(pwm) <= 40, V = 0; else, V = sign(pwm)*(abs(pwm)-40)*12/255; end
    tau_dist = 0;
    if d.push_steps > 0, tau_dist = 0.030; d.push_steps = d.push_steps - 1; end
    dt = Ts/4; x = d.x;
    for ii = 1:4
        k1 = demo_ode(x, V, tau_dist, k_ph, Ra_ph);
        k2 = demo_ode(x + 0.5*dt*k1, V, tau_dist, k_ph, Ra_ph);
        k3 = demo_ode(x + 0.5*dt*k2, V, tau_dist, k_ph, Ra_ph);
        k4 = demo_ode(x + dt*k3, V, tau_dist, k_ph, Ra_ph);
        x = x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
    end
    d.x = x; d.t = d.t + Ts;
    s = struct('t', d.t, 'th0_deg', rad2deg(x(3)), 'th1_deg', rad2deg(wrap_rad(x(1))), ...
               'u_nm', tau, 'pwm', pwm, 'mode', d.mode);
end

function dx = demo_ode(x, V, tau_dist, k_ph, Ra_ph)
    a = x(1); ad = x(2); td = x(4);
    g = 9.80665; m1 = 0.10220; L0 = 0.12455; l1 = 0.062185;
    J0 = 1.40687e-3 + 0.0024; J1 = 7.63398e-4;
    b0 = 0.003 + 0.00014728 + k_ph^2/Ra_ph; b1 = 0.0002;
    tau_m = (k_ph/Ra_ph)*V;
    M11 = J1; M12 = -m1*L0*l1*cos(a); M22 = J0 + J1*sin(a)^2;
    r1 = m1*g*l1*sin(a) + J1*sin(a)*cos(a)*td^2 - b1*ad + tau_dist;
    r2 = tau_m - m1*L0*l1*sin(a)*ad^2 - 2*J1*sin(a)*cos(a)*td*ad - b0*td;
    detM = M11*M22 - M12*M12;
    dx = [ad; (M22*r1 - M12*r2)/detM; td; (-M12*r1 + M11*r2)/detM];
end

