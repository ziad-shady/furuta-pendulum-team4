%% TUNE_FURUTA_CONTROLLERS.M  —  External Tuning Script (LQR, Pole Placement & PID)
%
% Edit ONLY Section 1 below, then click Run.
% This script:
%   1) Computes 500 Hz discrete LQR (K_hil) and Pole Placement (K_pp) gains
%      using the CAD Furuta pendulum parameters.
%   2) Checks controllability, observability, closed-loop stability, PWM/deg
%      sensitivity, and dead-zone gain-reduction margins (35% .. 240%).
%   3) Pushes all gains (LQR, Pole Placement, and Single-Block PID) into:
%        - Furuta_Hold_PID_ESP32.slx  (hardware-only ESP32 model)
%        - Furuta_Hold_PID.slx        (continuous ode23t + Simscape 3D CAD model)
%        - MATLAB base workspace      (picked up by Furuta_Digital_Twin_Dashboard Demo)
%   4) If a model is currently RUNNING (Normal sim or ESP32 Monitor & Tune),
%      calls SimulationCommand='update' to push new gains LIVE over XCP without
%      stopping or rebuilding. It NEVER flashes the ESP32 and NEVER changes
%      Ctrl_Select.
%
% State order (SI: rad, rad/s):  x = [alpha; alpha_dot; theta - theta_ref; theta_dot]
% Control law (LQR & PP):        tau = -K * x

clc;

%% ==================== 1. EDIT PARAMETERS HERE ====================
% --- Controller 1: LQR (500 Hz discrete mechanical plant, matches hold_lqr_gain.m) ---
Q_lqr            = [6, 0.005, 0.003, 0.015];   % [pend_angle, pend_rate, arm_pos, arm_rate]
R_lqr            = 8;                          % torque effort weight (higher = softer)
USE_CUSTOM_K_LQR = false;                      % set true to override with K_lqr_override
K_lqr_override   = [1.2603996896167193, 0.10074158173765396, -0.017439676271586102, -0.048135133355894304];

% --- Controller 2: Pole Placement (500 Hz discrete rotor-inertia plant) ---
poles_pp         = [-2, -3, -10, -24];         % desired continuous-equivalent poles (rad/s)
USE_CUSTOM_K_PP  = false;                      % set true to override with K_pp_override
K_pp_override    = [];                         % e.g. [1.5193, 0.1566, -0.0507, -0.0528]

% --- Controller 3: Pure single parallel PID, +/-0.45 N*m, internal IC = 0 ---
% e = 0 - wrapped pendulum angle. Zero extra helper blocks attached to PID.
P_pid            = 2.5;                        % proportional gain (N*m/rad)
I_pid            = 10.0;                       % integral gain (N*m/(rad*s))
D_pid            = 0.15;                       % derivative gain (N*m*s/rad)
N_pid            = 35.0;                       % derivative filter coefficient (rad/s)

% --- Push / Safety Options ---
PUSH_TO_ESP32_MODEL  = true;                   % D:\data\Furuta_Hold_New\Model\Furuta_Hold_PID_ESP32.slx
PUSH_TO_CAD_MODEL    = true;                   % D:\data\Furuta_Hold_New\Model\Furuta_Hold_PID.slx
PUSH_TO_SIM_MODEL    = true;                   % D:\data\Furuta_Hold_New\Model\Furuta_Hold_Sim_3Ctrl.slx
PUSH_LIVE_IF_RUNNING = true;                   % push over XCP / live sim via SimulationCommand='update'
SAVE_MODELS          = true;                   % save .slx when not actively running
ALLOW_UNSAFE_GAINS   = false;                  % keep false to block unstable / violent gains

%% ==================== 2. PLANT MODEL, DESIGN & SAFETY CHECKS ====================
Ts     = 0.002;                                % 500 Hz discrete control rate
m1     = 0.10220;                              % pendulum mass (kg)
L0     = 0.12455;                              % rotary arm length (m)
l1     = 0.062185;                             % pendulum CoM distance from pivot (m)
g      = 9.80665;                              % gravity (m/s^2)
J0_m   = 0.00140687;                           % mechanical arm inertia (kg*m^2)
J_rot  = 0.0024;                               % reflected motor rotor+gearbox inertia (kg*m^2)
J1     = 0.000763398;                          % pendulum inertia about pivot (kg*m^2)
b0_m   = 0.003;                                % arm viscous damping (N*m*s/rad)
Dr     = 0.00014728;                           % motor viscous damping (N*m*s/rad)
b1     = 0.0002;                               % pendulum viscous damping (N*m*s/rad)
bc     = m1 * L0 * l1;
hc     = m1 * g  * l1;

% Motor conversion used inside ESP32_Hardware_IO/Actuation/MATLAB Function3
k_hw   = 12 * 60 / (2 * pi * 255);
R_hw   = 14.095;
pwm_per_Nm  = (R_hw / k_hw) * (255 / 12);      % ~666.52 PWM counts per N*m
pwm_per_deg = pwm_per_Nm * (pi / 180);         % ~11.63 PWM counts per (N*m/rad * deg)

makeAB = @(J0, b0) deal( ...
    [0 1 0 0; ...
     J0*hc/(J0*J1-bc^2) -J0*b1/(J0*J1-bc^2) 0 -bc*b0/(J0*J1-bc^2); ...
     0 0 0 1; ...
     bc*hc/(J0*J1-bc^2) -bc*b1/(J0*J1-bc^2) 0 -J1*b0/(J0*J1-bc^2)], ...
    [0; bc/(J0*J1-bc^2); 0; J1/(J0*J1-bc^2)]);

% Mechanical-only plant (exact match to original hold_lqr_gain.m)
[A_m, B_m] = makeAB(J0_m, b0_m);
M_m = expm([A_m, B_m; zeros(1,5)] * Ts);
Ad_m = M_m(1:4, 1:4); Bd_m = M_m(1:4, 5);

% Full rotor-inertia plant (used for Pole Placement & safety checks)
[A_tot, B_tot] = makeAB(J0_m + J_rot, b0_m + Dr);
M_t = expm([A_tot, B_tot; zeros(1,5)] * Ts);
Ad_tot = M_t(1:4, 1:4); Bd_tot = M_t(1:4, 5);

% Validate inputs
validateattributes(Q_lqr, {'double'}, {'vector','numel',4,'real','finite','nonnegative'});
validateattributes(R_lqr, {'double'}, {'scalar','real','finite','positive'});
validateattributes(poles_pp, {'double'}, {'vector','numel',4,'finite'});
assert(all(real(poles_pp) < 0), 'All desired Pole Placement poles must have negative real part.');
for value = {P_pid, I_pid, D_pid}
    validateattributes(value{1}, {'double'}, {'scalar','real','finite','nonnegative'});
end
validateattributes(N_pid, {'double'}, {'scalar','real','finite','positive'});
assert(Ts*N_pid < 2, 'The forward-Euler derivative filter requires Ts*N_pid < 2.');

% Compute LQR gain (K_hil)
Q_hil = diag(Q_lqr);
R_hil = R_lqr;
if USE_CUSTOM_K_LQR
    validateattributes(K_lqr_override, {'double'}, {'vector','numel',4,'real','finite'});
    K_hil = reshape(K_lqr_override, 1, 4);
    lqr_src = 'CUSTOM OVERRIDE';
else
    [K_hil, ~, ~] = dlqr(Ad_m, Bd_m, Q_hil, R_hil);
    lqr_src = sprintf('dlqr(Ad_m, Bd_m, diag(%s), %g)', mat2str(Q_lqr), R_lqr);
end

% Compute Pole Placement gain (K_pp)
if USE_CUSTOM_K_PP
    validateattributes(K_pp_override, {'double'}, {'vector','numel',4,'real','finite'});
    K_pp = reshape(K_pp_override, 1, 4);
    pp_src = 'CUSTOM OVERRIDE';
else
    z_poles = exp(poles_pp * Ts);
    K_pp = place(Ad_tot, Bd_tot, z_poles);
    pp_src = sprintf('place(Ad_tot, Bd_tot, exp(%s*Ts))', mat2str(poles_pp));
end

% Closed-loop poles & robustness metrics
z_lqr = eig(Ad_tot - Bd_tot * K_hil);
z_pp  = eig(Ad_tot - Bd_tot * K_pp);
s_lqr = log(z_lqr) / Ts;
s_pp  = log(z_pp) / Ts;
rho_lqr = max(abs(z_lqr));
rho_pp  = max(abs(z_pp));

fprintf('=================================================================\n');
fprintf('  FURUTA PENDULUM CONTROLLER TUNING  (500 Hz, R_hw = %.3f Ohm)\n', R_hw);
fprintf('=================================================================\n');
fprintf('  Controllability rank (Ad_tot, Bd_tot) : %d / 4\n', rank(ctrb(Ad_tot, Bd_tot)));
fprintf('  Observability   rank (angles only)    : %d / 4\n', rank(obsv(Ad_tot, [1 0 0 0; 0 0 1 0])));
fprintf('  Actuation scale                       : %.2f PWM/Nm  (%.2f PWM/(Nm/rad * deg))\n', pwm_per_Nm, pwm_per_deg);

fprintf('\n--- [1] LQR (%s) ---\n', lqr_src);
fprintf('  K_hil         = [%.10g, %.10g, %.10g, %.10g]\n', K_hil);
fprintf('  max|z| (full) = %.6f  |  PWM/deg = %.2f\n', rho_lqr, abs(K_hil(1)) * pwm_per_deg);
fprintf('  cont-eq poles = %s\n', mat2str(s_lqr.', 4));

fprintf('\n--- [2] Pole Placement (%s) ---\n', pp_src);
fprintf('  K_pp          = [%.10g, %.10g, %.10g, %.10g]\n', K_pp);
fprintf('  max|z| (full) = %.6f  |  PWM/deg = %.2f\n', rho_pp, abs(K_pp(1)) * pwm_per_deg);
fprintf('  cont-eq poles = %s\n', mat2str(s_pp.', 4));

fprintf('\n--- [3] Pure Single PID (Parallel, +/-0.45 Nm, internal IC=0) ---\n');
fprintf('  P_pid=%.4g, I_pid=%.4g, D_pid=%.4g, N_pid=%.4g  |  PWM/deg=%.2f\n', ...
    P_pid, I_pid, D_pid, N_pid, abs(P_pid) * pwm_per_deg);

fprintf('\n--- Dead-Zone / Gain-Mismatch Robustness Sweep on (Ad_tot, Bd_tot) ---\n');
scales = [0.35, 0.50, 1.00, 2.40];
fprintf('  Scale  |  LQR max|z|  |   PP max|z|\n');
fprintf('  -------+--------------+-------------\n');
for sc = scales
    fprintf('  %4.0f%%  |   %.6f   |   %.6f\n', ...
        100*sc, max(abs(eig(Ad_tot - Bd_tot*(sc*K_hil)))), max(abs(eig(Ad_tot - Bd_tot*(sc*K_pp)))));
end

% Safety checks (block unstable or violently chattering gains)
issues = {};
if rho_lqr >= 1.0, issues{end+1} = sprintf('LQR unstable on rotor-inertia plant (max|z| = %.5f >= 1)', rho_lqr); end
if rho_pp  >= 1.0, issues{end+1} = sprintf('Pole Placement unstable on rotor-inertia plant (max|z| = %.5f >= 1)', rho_pp); end
if abs(K_hil(1)) > 5.0, issues{end+1} = sprintf('LQR |K(1)| = %.3f > 5.0 (excessive PWM chatter risk)', abs(K_hil(1))); end
if abs(K_pp(1))  > 5.0, issues{end+1} = sprintf('Pole Placement |K(1)| = %.3f > 5.0 (excessive PWM chatter risk)', abs(K_pp(1))); end

if ~isempty(issues)
    msg = strjoin(issues, ' | ');
    if ALLOW_UNSAFE_GAINS
        warning('ALLOW_UNSAFE_GAINS=true — proceeding despite: %s', msg);
    else
        error('Safety check blocked push: %s\n(Adjust weights/poles or set ALLOW_UNSAFE_GAINS=true to override.)', msg);
    end
else
    fprintf('\n[OK] Nominal LQR and PP checks passed. PID gains have input checks only.\n');
end

%% ==================== 3. PUSH TO MODELS, BASE WORKSPACE & LIVE XCP ====================
% Export to base workspace (used automatically by Furuta_Digital_Twin_Dashboard Demo mode)
assignin('base', 'K_hil',     K_hil);
assignin('base', 'K_pp',      K_pp);
assignin('base', 'poles_pp',  poles_pp);
assignin('base', 'P_pid',     P_pid);
assignin('base', 'I_pid',     I_pid);
assignin('base', 'D_pid',     D_pid);
assignin('base', 'N_pid',     N_pid);
fprintf('\n[OK] Exported tuned gains to MATLAB base workspace.\n');

modelDir = fullfile(fileparts(mfilename('fullpath')), 'Model');
targets = {};
if PUSH_TO_ESP32_MODEL, targets{end+1} = 'Furuta_Hold_PID_ESP32'; end
if PUSH_TO_CAD_MODEL,   targets{end+1} = 'Furuta_Hold_PID'; end
if PUSH_TO_SIM_MODEL,   targets{end+1} = 'Furuta_Hold_Sim_3Ctrl'; end

prevPwd = pwd;
restorePwd = onCleanup(@() cd(prevPwd));

for ti = 1:numel(targets)
    mdl = targets{ti};
    slxPath = fullfile(modelDir, [mdl '.slx']);
    if ~isfile(slxPath)
        warning('Model file not found: %s (skipped)', slxPath);
        continue;
    end
    wasLoaded = bdIsLoaded(mdl);
    if wasLoaded
        assert(strcmpi(get_param(mdl,'FileName'), slxPath), ...
            'A different copy of %s is open. Close it before tuning this project.', mdl);
    else
        if ismember(mdl, {'Furuta_Hold_PID', 'Furuta_Hold_Sim_3Ctrl'}) && isfolder(modelDir)
            cd(modelDir);
        end
        load_system(slxPath);
    end
    assert(getSimulinkBlockHandle([mdl '/Controller_Mux']) ~= -1, ...
        'Reload the updated 3-controller model before tuning %s.', mdl);
    mw = get_param(mdl, 'ModelWorkspace');
    try mw.clear('T_speed_pid', 'arm_Kp', 'arm_Kd', 'K_arm_pid'); catch, end
    mw.assignin('K_hil',     K_hil);
    mw.assignin('Q_hil',     Q_hil);
    mw.assignin('R_hil',     R_hil);
    mw.assignin('K_pp',      K_pp);
    mw.assignin('poles_pp',  poles_pp);
    mw.assignin('P_pid',     P_pid);
    mw.assignin('I_pid',     I_pid);
    mw.assignin('D_pid',     D_pid);
    mw.assignin('N_pid',     N_pid);

    simStatus = get_param(mdl, 'SimulationStatus');
    isRunning = ismember(simStatus, {'running', 'external', 'paused'});

    if isRunning
        if PUSH_LIVE_IF_RUNNING
            try
                set_param(mdl, 'SimulationCommand', 'update');
                fprintf('[OK] %s accepted an update request (%s). Check the target separately.\n', mdl, simStatus);
            catch ME
                warning('Live update failed on %s: %s', mdl, ME.message);
            end
        else
            fprintf('[INFO] %s is %s — ModelWorkspace updated (live update disabled).\n', mdl, simStatus);
        end
    else
        if SAVE_MODELS
            save_system(mdl);
            fprintf('[OK] Updated & saved %s (Ctrl_Select untouched; ESP32 NOT flashed).\n', mdl);
        else
            fprintf('[OK] Updated %s in memory (SAVE_MODELS=false).\n', mdl);
        end
        if ~wasLoaded && SAVE_MODELS
            close_system(mdl, 0);
        end
    end
end

fprintf('\nDone. Active Ctrl_Select and hardware flash state were left unchanged.\n');
