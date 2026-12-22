%% ========================================================================
%  FINAL-YEAR ELECTRICAL ENGINEERING PROJECT
%  Title: Harmonic Analysis and Mitigation in an IEEE 5-Bus Power System
%         Using MATLAB/Simulink
%
%  Description:
%    Programmatically builds, validates, simulates, and analyzes a 3-phase,
%    50 Hz IEEE 5-bus distribution network (33 kV / 11 kV) with:
%      - Three-phase AC slack source at Bus 1 (33 kV, 50 Hz)
%      - Four Three-Phase PI Section transmission/distribution lines
%      - Two 33/11 kV step-down transformers (T1: Bus 2->4, T2: Bus 3->5)
%      - Four balanced linear Three-Phase Series RLC loads (Bus 2 to Bus 5)
%      - Nonlinear 6-pulse diode rectifier load with R-L DC load at Bus 5
%      - Switchable 5th-harmonic (250 Hz) passive shunt LC filter at Bus 5
%      - V-I measurement blocks, Scopes, To Workspace loggers, and powergui
%
%  Tested on: MATLAB R2024b (Simulink + Simscape Electrical / sps_lib)
% =========================================================================

clear; clc; close all;

%% ========================================================================
%  SECTION 1: ENVIRONMENT & LIBRARY COMPATIBILITY CHECK
% =========================================================================
fprintf('================================================================\n');
fprintf(' IEEE 5-Bus Harmonic Analysis & Mitigation - Automated Builder\n');
fprintf('================================================================\n');
fprintf('MATLAB Version : %s\n', version);

outputDir = fileparts(mfilename('fullpath'));
if isempty(outputDir)
    outputDir = pwd;
end
cd(outputDir);

% Verify Simulink and Simscape Electrical Specialized Power Systems
try
    load_system('simulink');
catch ME
    error('Simulink could not be loaded: %s', ME.message);
end

spsLibName = '';
try
    load_system('sps_lib');
    spsLibName = 'sps_lib';
    fprintf('Power Library  : sps_lib loaded successfully.\n');
catch
    try
        load_system('powerlib');
        spsLibName = 'powerlib';
        fprintf('Power Library  : legacy powerlib loaded successfully.\n');
    catch ME
        error(['Simscape Electrical Specialized Power Systems (sps_lib / powerlib) ' ...
               'is required but could not be loaded.\nDetails: %s'], ME.message);
    end
end

%% ========================================================================
%  SECTION 2: ELECTRICAL SYSTEM & PASSIVE FILTER PARAMETER DESIGN
% =========================================================================
% Nominal System Parameters
f0          = 50;           % Nominal system frequency (Hz)
V_HV        = 33e3;         % Primary sub-transmission voltage, L-L RMS (V)
V_LV        = 11e3;         % Secondary distribution voltage, L-L RMS (V)
S_base      = 100e6;        % System base power (VA)

% --- Bus 1: Slack / Swing Source (33 kV) ---
S_sc1       = 750e6;        % Three-phase short-circuit level (VA)
XR_src      = 10;           % Source X/R ratio

% --- Transmission / Distribution Lines (Three-Phase PI Section) ---
% 33 kV Overhead Lines (r1, r0 in Ohm/km; l1, l0 in H/km; c1, c0 in F/km)
R_33kV      = [0.25, 0.65];
L_33kV      = [1.15e-3, 3.50e-3];
C_33kV      = [10.5e-9, 6.00e-9];
len_1_2     = 6;            % Bus 1 - Bus 2 length (km)
len_1_3     = 8;            % Bus 1 - Bus 3 length (km)
len_2_3     = 5;            % Bus 2 - Bus 3 length (km)

% 11 kV Distribution Feeder (Bus 4 - Bus 5)
R_11kV      = [0.32, 0.85];
L_11kV      = [1.05e-3, 3.20e-3];
C_11kV      = [12.0e-9, 7.00e-9];
len_4_5     = 3;            % Bus 4 - Bus 5 length (km)

% --- Step-Down Transformers T1 (Bus 2->4) and T2 (Bus 3->5) ---
S_tx        = 10e6;         % Transformer rating (VA)
R_tx_pu     = 0.005;        % Per-winding resistance (pu)
L_tx_pu     = 0.030;        % Per-winding leakage inductance (pu) -> Xeq = 6%
Rm_pu       = 500;          % Magnetizing resistance (pu)
Lm_pu       = 500;          % Magnetizing inductance (pu)

% --- Linear Balanced Three-Phase Series RLC Loads ---
P_L2 = 2.0e6;   Q_L2 = 0.8e6;   % Bus 2 (33 kV)
P_L3 = 1.8e6;   Q_L3 = 0.7e6;   % Bus 3 (33 kV)
P_L4 = 1.5e6;   Q_L4 = 0.5e6;   % Bus 4 (11 kV)
P_L5 = 1.0e6;   Q_L5 = 0.3e6;   % Bus 5 (11 kV)

% --- Nonlinear Load at Bus 5 (11 kV): 6-Pulse Diode Rectifier + R-L DC ---
R_dc        = 75;           % DC load resistance (Ohm) -> ~2.94 MW
L_dc        = 0.25;         % DC smoothing inductance (H)
Ron_diode   = 1e-3;         % Diode forward resistance (Ohm)
Vf_diode    = 0.8;          % Diode forward voltage drop (V)

% --- Passive Shunt LC Filter Tuned to 5th Harmonic (250 Hz) at Bus 5 ---
h_tune      = 5;            % Target harmonic order (5th)
f_tune      = h_tune * f0;  % Resonant frequency = 250 Hz
Qc_filter   = 1.2e6;        % Reactive power compensation at 50 Hz (var)
Q_factor    = 40;           % Quality factor for damping & stability

% Exact Analytical Filter Calculations:
% Net capacitive reactance at 50 Hz: X_net = V_LV^2 / Qc_filter
X_net_50    = (V_LV^2) / Qc_filter;
% Accounting for series inductor at f0: X_C50 - X_L50 = X_C50*(1 - 1/h^2)
X_C_50      = X_net_50 * (h_tune^2) / (h_tune^2 - 1);
C_filter    = 1 / (2 * pi * f0 * X_C_50);
% Tune L_filter to f_tune = 250 Hz: 2*pi*f_tune*L = 1/(2*pi*f_tune*C)
L_filter    = 1 / ((2 * pi * f_tune)^2 * C_filter);
% Inherent series damping resistance from Quality Factor Q = sqrt(L/C)/R
Z0_filter   = sqrt(L_filter / C_filter);
R_filter    = Z0_filter / Q_factor;

% Simulation Timing Parameters
Ts          = 20e-6;        % Discrete sample time (20 us -> 50 kHz, 1000 pts/cycle)
t_filter_on = 0.25;         % Filter breaker closes at t = 0.25 s
t_stop      = 0.50;         % Total simulation duration (s)

fprintf('\n--- Designed 5th-Harmonic Passive LC Filter (Bus 5, 11 kV) ---\n');
fprintf('  Tuned Frequency (f_r) : %.2f Hz (h = %d)\n', f_tune, h_tune);
fprintf('  Reactive Rating (Q_c) : %.2f Mvar @ %.0f kV, %.0f Hz\n', Qc_filter/1e6, V_LV/1e3, f0);
fprintf('  Filter Capacitance C_f: %.4f uF\n', C_filter*1e6);
fprintf('  Filter Inductance  L_f: %.4f mH\n', L_filter*1e3);
fprintf('  Damping Resistance R_f: %.4f Ohm (Q = %d)\n', R_filter, Q_factor);
fprintf('  Verify Resonance Freq : %.2f Hz\n', 1/(2*pi*sqrt(L_filter*C_filter)));

%% ========================================================================
%  SECTION 3: PROGRAMMATIC SIMULINK MODEL CREATION
% =========================================================================
modelName = 'IEEE_5Bus_Harmonic_Analysis';
slxPath   = fullfile(outputDir, [modelName '.slx']);

if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if exist(slxPath, 'file')
    delete(slxPath);
end

fprintf('\nBuilding Simulink model "%s"...\n', modelName);
new_system(modelName);
load_system(modelName);

% Configure Simulink Solver Settings
set_param(modelName, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'FixedStepDiscrete', ...
    'FixedStep', num2str(Ts), ...
    'StartTime', '0.0', ...
    'StopTime', num2str(t_stop));

% Helper to safely resolve sps_lib block path
blkPath = @(subpath) [spsLibName '/' subpath];

% -------------------------------------------------------------------------
% 3.1 Add powergui Block
% -------------------------------------------------------------------------
add_block(blkPath('powergui'), [modelName '/powergui'], ...
    'Position', [40, 30, 145, 75], ...
    'SimulationMode', 'Discrete', ...
    'SampleTime', num2str(Ts), ...
    'frequency', num2str(f0), ...
    'Pbase', num2str(S_base), ...
    'UnitsV', 'kV', ...
    'UnitsW', 'MW', ...
    'RestoreLinks', 'warning');

% -------------------------------------------------------------------------
% 3.2 Bus 1 (33 kV Slack Source) + Bus 1 V-I Measurement
% -------------------------------------------------------------------------
add_block(blkPath('Sources/Three-Phase Source'), [modelName '/Bus1_Source_33kV'], ...
    'Position', [50, 220, 130, 290], ...
    'BackgroundColor', 'lightBlue', ...
    'InternalConnection', 'Yg', ...
    'Voltage', num2str(V_HV), ...
    'PhaseAngle', '0', ...
    'Frequency', num2str(f0), ...
    'NonIdealSource', 'on', ...
    'SpecifyImpedance', 'off', ...
    'ShortCircuitLevel', num2str(S_sc1), ...
    'BaseVoltage', num2str(V_HV), ...
    'XRratio', num2str(XR_src), ...
    'BusType', 'swing');

add_block(blkPath('Sensors and Measurements/Three-Phase V-I Measurement'), [modelName '/Bus1_VI'], ...
    'Position', [195, 220, 245, 290], ...
    'BackgroundColor', 'yellow', ...
    'VoltageMeasurement', 'phase-to-ground', ...
    'CurrentMeasurement', 'yes');

% -------------------------------------------------------------------------
% 3.3 33 kV Transmission Lines (Line 1-2, Line 1-3, Line 2-3)
% -------------------------------------------------------------------------
add_block(blkPath('Power Grid Elements/Three-Phase PI Section Line'), [modelName '/Line_1_2'], ...
    'Position', [330, 130, 430, 190], ...
    'BackgroundColor', 'cyan', ...
    'Length', num2str(len_1_2), ...
    'Frequency', num2str(f0), ...
    'Resistances', mat2str(R_33kV), ...
    'Inductances', mat2str(L_33kV), ...
    'Capacitances', mat2str(C_33kV));

add_block(blkPath('Power Grid Elements/Three-Phase PI Section Line'), [modelName '/Line_1_3'], ...
    'Position', [330, 320, 430, 380], ...
    'BackgroundColor', 'cyan', ...
    'Length', num2str(len_1_3), ...
    'Frequency', num2str(f0), ...
    'Resistances', mat2str(R_33kV), ...
    'Inductances', mat2str(L_33kV), ...
    'Capacitances', mat2str(C_33kV));

add_block(blkPath('Power Grid Elements/Three-Phase PI Section Line'), [modelName '/Line_2_3'], ...
    'Position', [450, 225, 510, 295], ...
    'Orientation', 'down', ...
    'BackgroundColor', 'cyan', ...
    'Length', num2str(len_2_3), ...
    'Frequency', num2str(f0), ...
    'Resistances', mat2str(R_33kV), ...
    'Inductances', mat2str(L_33kV), ...
    'Capacitances', mat2str(C_33kV));

% -------------------------------------------------------------------------
% 3.4 Bus 2 (33 kV) & Bus 3 (33 kV) V-I Measurements and Linear Loads
% -------------------------------------------------------------------------
add_block(blkPath('Sensors and Measurements/Three-Phase V-I Measurement'), [modelName '/Bus2_VI'], ...
    'Position', [560, 130, 610, 190], ...
    'BackgroundColor', 'yellow', ...
    'VoltageMeasurement', 'phase-to-ground', ...
    'CurrentMeasurement', 'yes');

add_block(blkPath('Passives/Three-Phase Series RLC Load'), [modelName '/Load_Bus2'], ...
    'Position', [625, 35, 685, 95], ...
    'Orientation', 'up', ...
    'BackgroundColor', 'green', ...
    'Configuration', 'Y (grounded)', ...
    'NominalVoltage', num2str(V_HV), ...
    'NominalFrequency', num2str(f0), ...
    'ActivePower', num2str(P_L2), ...
    'InductivePower', num2str(Q_L2), ...
    'CapacitivePower', '0', ...
    'LoadType', 'constant Z');

add_block(blkPath('Sensors and Measurements/Three-Phase V-I Measurement'), [modelName '/Bus3_VI'], ...
    'Position', [560, 320, 610, 380], ...
    'BackgroundColor', 'yellow', ...
    'VoltageMeasurement', 'phase-to-ground', ...
    'CurrentMeasurement', 'yes');

add_block(blkPath('Passives/Three-Phase Series RLC Load'), [modelName '/Load_Bus3'], ...
    'Position', [625, 425, 685, 485], ...
    'Orientation', 'down', ...
    'BackgroundColor', 'green', ...
    'Configuration', 'Y (grounded)', ...
    'NominalVoltage', num2str(V_HV), ...
    'NominalFrequency', num2str(f0), ...
    'ActivePower', num2str(P_L3), ...
    'InductivePower', num2str(Q_L3), ...
    'CapacitivePower', '0', ...
    'LoadType', 'constant Z');

% -------------------------------------------------------------------------
% 3.5 Step-Down Transformers T1 (Bus 2->4) and T2 (Bus 3->5): 33 kV / 11 kV
% -------------------------------------------------------------------------
txW1 = sprintf('[%g, %g, %g]', V_HV, R_tx_pu, L_tx_pu);
txW2 = sprintf('[%g, %g, %g]', V_LV, R_tx_pu, L_tx_pu);
txNom = sprintf('[%g, %g]', S_tx, f0);

add_block(blkPath('Power Grid Elements/Three-Phase Transformer (Two Windings)'), [modelName '/Transformer_T1'], ...
    'Position', [710, 125, 790, 195], ...
    'BackgroundColor', 'orange', ...
    'Winding1Connection', 'Yg', ...
    'Winding2Connection', 'Yg', ...
    'UNITS', 'pu', ...
    'NominalPower', txNom, ...
    'Winding1', txW1, ...
    'Winding2', txW2, ...
    'Rm', num2str(Rm_pu), ...
    'Lm', num2str(Lm_pu));

add_block(blkPath('Power Grid Elements/Three-Phase Transformer (Two Windings)'), [modelName '/Transformer_T2'], ...
    'Position', [710, 315, 790, 385], ...
    'BackgroundColor', 'orange', ...
    'Winding1Connection', 'Yg', ...
    'Winding2Connection', 'Yg', ...
    'UNITS', 'pu', ...
    'NominalPower', txNom, ...
    'Winding1', txW1, ...
    'Winding2', txW2, ...
    'Rm', num2str(Rm_pu), ...
    'Lm', num2str(Lm_pu));

% -------------------------------------------------------------------------
% 3.6 Bus 4 (11 kV), Line 4-5 (11 kV), and Bus 5 PCC (11 kV)
% -------------------------------------------------------------------------
add_block(blkPath('Sensors and Measurements/Three-Phase V-I Measurement'), [modelName '/Bus4_VI'], ...
    'Position', [850, 130, 900, 190], ...
    'BackgroundColor', 'yellow', ...
    'VoltageMeasurement', 'phase-to-ground', ...
    'CurrentMeasurement', 'yes');

add_block(blkPath('Passives/Three-Phase Series RLC Load'), [modelName '/Load_Bus4'], ...
    'Position', [920, 35, 980, 95], ...
    'Orientation', 'up', ...
    'BackgroundColor', 'green', ...
    'Configuration', 'Y (grounded)', ...
    'NominalVoltage', num2str(V_LV), ...
    'NominalFrequency', num2str(f0), ...
    'ActivePower', num2str(P_L4), ...
    'InductivePower', num2str(Q_L4), ...
    'CapacitivePower', '0', ...
    'LoadType', 'constant Z');

add_block(blkPath('Power Grid Elements/Three-Phase PI Section Line'), [modelName '/Line_4_5'], ...
    'Position', [930, 225, 990, 295], ...
    'Orientation', 'down', ...
    'BackgroundColor', 'cyan', ...
    'Length', num2str(len_4_5), ...
    'Frequency', num2str(f0), ...
    'Resistances', mat2str(R_11kV), ...
    'Inductances', mat2str(L_11kV), ...
    'Capacitances', mat2str(C_11kV));

% Bus 5 PCC Measurement (Measures net utility current entering Bus 5 PCC)
add_block(blkPath('Sensors and Measurements/Three-Phase V-I Measurement'), [modelName '/Bus5_VI'], ...
    'Position', [1030, 320, 1080, 380], ...
    'BackgroundColor', 'yellow', ...
    'VoltageMeasurement', 'phase-to-ground', ...
    'CurrentMeasurement', 'yes');

add_block(blkPath('Passives/Three-Phase Series RLC Load'), [modelName '/Load_Bus5'], ...
    'Position', [1100, 195, 1160, 255], ...
    'Orientation', 'up', ...
    'BackgroundColor', 'green', ...
    'Configuration', 'Y (grounded)', ...
    'NominalVoltage', num2str(V_LV), ...
    'NominalFrequency', num2str(f0), ...
    'ActivePower', num2str(P_L5), ...
    'InductivePower', num2str(Q_L5), ...
    'CapacitivePower', '0', ...
    'LoadType', 'constant Z');

% -------------------------------------------------------------------------
% 3.7 Nonlinear Load at Bus 5: 6-Pulse Diode Rectifier + R-L DC Load
% -------------------------------------------------------------------------
add_block(blkPath('Sensors and Measurements/Three-Phase V-I Measurement'), [modelName '/Rectifier_VI'], ...
    'Position', [1210, 320, 1260, 380], ...
    'BackgroundColor', 'yellow', ...
    'VoltageMeasurement', 'phase-to-ground', ...
    'CurrentMeasurement', 'yes');

add_block(blkPath('Power Electronics/Universal Bridge'), [modelName '/Six_Pulse_Rectifier'], ...
    'Position', [1320, 315, 1395, 385], ...
    'BackgroundColor', 'magenta', ...
    'Arms', '3', ...
    'Device', 'Diodes', ...
    'Ron', num2str(Ron_diode), ...
    'ForwardVoltage', num2str(Vf_diode), ...
    'SnubberResistance', '1e5', ...
    'SnubberCapacitance', 'inf');

add_block(blkPath('Passives/Series RLC Branch'), [modelName '/DC_RL_Load'], ...
    'Position', [1455, 325, 1515, 375], ...
    'Orientation', 'down', ...
    'BackgroundColor', 'red', ...
    'BranchType', 'RL', ...
    'Resistance', num2str(R_dc), ...
    'Inductance', num2str(L_dc));

% -------------------------------------------------------------------------
% 3.8 Passive Shunt 5th-Harmonic LC Filter + Breaker at Bus 5 PCC
% -------------------------------------------------------------------------
add_block(blkPath('Power Grid Elements/Three-Phase Breaker'), [modelName '/Filter_Breaker'], ...
    'Position', [1170, 445, 1230, 505], ...
    'BackgroundColor', 'gray', ...
    'InitialState', 'open', ...
    'SwitchA', 'on', ...
    'SwitchB', 'on', ...
    'SwitchC', 'on', ...
    'SwitchTimes', mat2str(t_filter_on), ...
    'External', 'off', ...
    'BreakerResistance', '0.01', ...
    'SnubberResistance', '1e6', ...
    'SnubberCapacitance', 'inf');

add_block(blkPath('Sensors and Measurements/Three-Phase V-I Measurement'), [modelName '/Filter_VI'], ...
    'Position', [1275, 445, 1325, 505], ...
    'BackgroundColor', 'yellow', ...
    'VoltageMeasurement', 'no', ...
    'CurrentMeasurement', 'yes');

add_block(blkPath('Passives/Three-Phase Series RLC Branch'), [modelName '/Harmonic_Filter_5th'], ...
    'Position', [1380, 445, 1460, 505], ...
    'BackgroundColor', 'cyan', ...
    'BranchType', 'RLC', ...
    'Resistance', num2str(R_filter), ...
    'Inductance', num2str(L_filter), ...
    'Capacitance', num2str(C_filter));

add_block(blkPath('Utilities/Ground'), [modelName '/Filter_Ground'], ...
    'Position', [1510, 460, 1540, 490]);

% -------------------------------------------------------------------------
% 3.9 Scopes and To Workspace Data Loggers (Structure With Time)
% -------------------------------------------------------------------------
logSpecs = { ...
    'Bus1_VI',      1, 'V_Bus1',   [275,  70, 335,  90]; ...
    'Bus1_VI',      2, 'I_Bus1',   [275, 100, 335, 120]; ...
    'Bus2_VI',      1, 'V_Bus2',   [635, 105, 695, 125]; ...
    'Bus2_VI',      2, 'I_Bus2',   [635, 130, 695, 150]; ...
    'Bus3_VI',      1, 'V_Bus3',   [635, 290, 695, 310]; ...
    'Bus3_VI',      2, 'I_Bus3',   [635, 315, 695, 335]; ...
    'Bus4_VI',      1, 'V_Bus4',   [935, 105, 995, 125]; ...
    'Bus4_VI',      2, 'I_Bus4',   [935, 130, 995, 150]; ...
    'Bus5_VI',      1, 'V_Bus5',   [1110,275,1170, 295]; ...
    'Bus5_VI',      2, 'I_Bus5',   [1110,305,1170, 325]; ...
    'Rectifier_VI', 1, 'V_Rect',   [1300,225,1360, 245]; ...
    'Rectifier_VI', 2, 'I_Rect',   [1300,255,1360, 275]; ...
    'Filter_VI',    1, 'I_Filter', [1375,410,1435, 430]  ...
};

for k = 1:size(logSpecs, 1)
    srcBlk  = logSpecs{k, 1};
    srcPort = logSpecs{k, 2};
    varName = logSpecs{k, 3};
    pos     = logSpecs{k, 4};
    twName  = ['Log_' varName];
    add_block('simulink/Sinks/To Workspace', [modelName '/' twName], ...
        'Position', pos, ...
        'VariableName', varName, ...
        'MaxDataPoints', 'inf', ...
        'Decimation', '1', ...
        'SaveFormat', 'Structure With Time', ...
        'SampleTime', num2str(Ts));
    add_line(modelName, sprintf('%s/%d', srcBlk, srcPort), [twName '/1'], 'autorouting', 'on');
end

% Add Scope Blocks for Interactive Waveform Observation
scopeDefs = { ...
    'Scope_Bus1_VI',          2, [205,  30,  245,  60]; ...
    'Scope_Bus2_VI',          2, [555,  45,  595,  75]; ...
    'Scope_Bus3_VI',          2, [555, 435,  595, 465]; ...
    'Scope_Bus4_VI',          2, [845,  45,  885,  75]; ...
    'Scope_Bus5_PCC_VI',      2, [1025,215, 1065, 245]; ...
    'Scope_Rectifier_Filter', 2, [1545,545, 1585, 580]  ...
};
for k = 1:size(scopeDefs, 1)
    add_block('simulink/Sinks/Scope', [modelName '/' scopeDefs{k, 1}], ...
        'Position', scopeDefs{k, 3}, ...
        'NumInputPorts', num2str(scopeDefs{k, 2}));
end

add_line(modelName, 'Bus1_VI/1', 'Scope_Bus1_VI/1', 'autorouting', 'on');
add_line(modelName, 'Bus1_VI/2', 'Scope_Bus1_VI/2', 'autorouting', 'on');
add_line(modelName, 'Bus2_VI/1', 'Scope_Bus2_VI/1', 'autorouting', 'on');
add_line(modelName, 'Bus2_VI/2', 'Scope_Bus2_VI/2', 'autorouting', 'on');
add_line(modelName, 'Bus3_VI/1', 'Scope_Bus3_VI/1', 'autorouting', 'on');
add_line(modelName, 'Bus3_VI/2', 'Scope_Bus3_VI/2', 'autorouting', 'on');
add_line(modelName, 'Bus4_VI/1', 'Scope_Bus4_VI/1', 'autorouting', 'on');
add_line(modelName, 'Bus4_VI/2', 'Scope_Bus4_VI/2', 'autorouting', 'on');
add_line(modelName, 'Bus5_VI/1', 'Scope_Bus5_PCC_VI/1', 'autorouting', 'on');
add_line(modelName, 'Bus5_VI/2', 'Scope_Bus5_PCC_VI/2', 'autorouting', 'on');
add_line(modelName, 'Rectifier_VI/2', 'Scope_Rectifier_Filter/1', 'autorouting', 'on');
add_line(modelName, 'Filter_VI/1',    'Scope_Rectifier_Filter/2', 'autorouting', 'on');

% -------------------------------------------------------------------------
% 3.10 Connect All Three-Phase Electrical Power Lines & Buses
% -------------------------------------------------------------------------
for p = 1:3
    % Bus 1 (33 kV): Source -> Bus1_VI -> Line 1-2 & Line 1-3
    add_line(modelName, sprintf('Bus1_Source_33kV/RConn%d', p), sprintf('Bus1_VI/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Bus1_VI/RConn%d', p), sprintf('Line_1_2/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Bus1_VI/RConn%d', p), sprintf('Line_1_3/LConn%d', p), 'autorouting', 'on');

    % Bus 2 (33 kV): Line 1-2 & Line 2-3 -> Bus2_VI -> Load_Bus2 & Transformer_T1
    add_line(modelName, sprintf('Line_1_2/RConn%d', p), sprintf('Bus2_VI/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Line_2_3/LConn%d', p), sprintf('Bus2_VI/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Bus2_VI/RConn%d', p), sprintf('Load_Bus2/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Bus2_VI/RConn%d', p), sprintf('Transformer_T1/LConn%d', p), 'autorouting', 'on');

    % Bus 3 (33 kV): Line 1-3 & Line 2-3 -> Bus3_VI -> Load_Bus3 & Transformer_T2
    add_line(modelName, sprintf('Line_1_3/RConn%d', p), sprintf('Bus3_VI/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Line_2_3/RConn%d', p), sprintf('Bus3_VI/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Bus3_VI/RConn%d', p), sprintf('Load_Bus3/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Bus3_VI/RConn%d', p), sprintf('Transformer_T2/LConn%d', p), 'autorouting', 'on');

    % Bus 4 (11 kV): Transformer_T1 -> Bus4_VI -> Load_Bus4 & Line 4-5
    add_line(modelName, sprintf('Transformer_T1/RConn%d', p), sprintf('Bus4_VI/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Bus4_VI/RConn%d', p), sprintf('Load_Bus4/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Bus4_VI/RConn%d', p), sprintf('Line_4_5/LConn%d', p), 'autorouting', 'on');

    % Bus 5 (11 kV PCC): Transformer_T2 & Line 4-5 -> Bus5_VI -> Load_Bus5, Rectifier_VI, Filter_Breaker
    add_line(modelName, sprintf('Transformer_T2/RConn%d', p), sprintf('Bus5_VI/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Line_4_5/RConn%d', p), sprintf('Bus5_VI/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Bus5_VI/RConn%d', p), sprintf('Load_Bus5/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Bus5_VI/RConn%d', p), sprintf('Rectifier_VI/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Bus5_VI/RConn%d', p), sprintf('Filter_Breaker/LConn%d', p), 'autorouting', 'on');

    % Nonlinear Rectifier AC Side
    add_line(modelName, sprintf('Rectifier_VI/RConn%d', p), sprintf('Six_Pulse_Rectifier/LConn%d', p), 'autorouting', 'on');

    % Passive 5th-Harmonic Filter Branch -> Star-Grounded Neutral
    add_line(modelName, sprintf('Filter_Breaker/RConn%d', p), sprintf('Filter_VI/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Filter_VI/RConn%d', p), sprintf('Harmonic_Filter_5th/LConn%d', p), 'autorouting', 'on');
    add_line(modelName, sprintf('Harmonic_Filter_5th/RConn%d', p), 'Filter_Ground/LConn1', 'autorouting', 'on');
end

% Rectifier DC Side (RConn1 = '+', RConn2 = '-')
add_line(modelName, 'Six_Pulse_Rectifier/RConn1', 'DC_RL_Load/LConn1', 'autorouting', 'on');
add_line(modelName, 'Six_Pulse_Rectifier/RConn2', 'DC_RL_Load/RConn1', 'autorouting', 'on');

% -------------------------------------------------------------------------
% 3.11 Add Descriptive Annotations to the Simulink Diagram
% -------------------------------------------------------------------------
annotations = { ...
    [350,   5], 'IEEE 5-BUS POWER SYSTEM: HARMONIC ANALYSIS & 5TH-HARMONIC PASSIVE LC MITIGATION (50 Hz)'; ...
    [ 45, 315], 'BUS 1 (33 kV)\nSwing Source (750 MVA)'; ...
    [525, 210], 'BUS 2 (33 kV)\nLoad: 2.0 MW, 0.8 Mvar'; ...
    [525, 400], 'BUS 3 (33 kV)\nLoad: 1.8 MW, 0.7 Mvar'; ...
    [820, 210], 'BUS 4 (11 kV)\nLoad: 1.5 MW, 0.5 Mvar'; ...
    [1010,400], 'BUS 5 (11 kV PCC)\nLinear + Nonlinear Load + Filter'; ...
    [1315,405], 'NONLINEAR LOAD\n6-Pulse Diode Rectifier + RL DC'; ...
    [1160,545], sprintf('PASSIVE SHUNT LC FILTER (250 Hz, 1.2 Mvar)\nCloses at t = %.2f s | L=%.2f mH, C=%.2f uF, R=%.3f Ohm', ...
                        t_filter_on, L_filter*1e3, C_filter*1e6, R_filter) ...
};
for k = 1:size(annotations, 1)
    a = Simulink.Annotation([modelName '/' sprintf('Note_%d', k)]);
    a.Text = sprintf(annotations{k, 2});
    a.Position = annotations{k, 1};
    a.FontSize = 10;
    a.FontWeight = 'bold';
end

% Save the Simulink model
save_system(modelName, slxPath);
fprintf('Saved Simulink model to: %s\n', slxPath);

% Export Simulink block diagram snapshot (optional visual check)
try
    print(['-s' modelName], '-dpng', '-r200', fullfile(outputDir, 'Fig0_Simulink_Model_Diagram.png'));
catch
end

%% ========================================================================
%  SECTION 4: RUN SIMULATION (BEFORE FILTERING & AFTER FILTERING)
% =========================================================================
fprintf('\nRunning simulation (0 to %.2f s, filter switches ON at %.2f s)...\n', t_stop, t_filter_on);
simOut = sim(modelName);
fprintf('Simulation completed successfully!\n');

% Extract logged signals from simOut
signals.V_Bus1   = simOut.get('V_Bus1');
signals.I_Bus1   = simOut.get('I_Bus1');
signals.V_Bus2   = simOut.get('V_Bus2');
signals.I_Bus2   = simOut.get('I_Bus2');
signals.V_Bus3   = simOut.get('V_Bus3');
signals.I_Bus3   = simOut.get('I_Bus3');
signals.V_Bus4   = simOut.get('V_Bus4');
signals.I_Bus4   = simOut.get('I_Bus4');
signals.V_Bus5   = simOut.get('V_Bus5');
signals.I_Bus5   = simOut.get('I_Bus5');
signals.I_Rect   = simOut.get('I_Rect');
signals.I_Filter = simOut.get('I_Filter');

%% ========================================================================
%  SECTION 5: FFT HARMONIC ANALYSIS & THD CALCULATION (BEFORE VS AFTER)
% =========================================================================
% Steady-state analysis windows (5 complete 50 Hz cycles = 0.10 s each)
win_before = [0.15, 0.25];  % Before filter closes (t < 0.25 s)
win_after  = [0.40, 0.50];  % After filter closes & settles (t >= 0.40 s)

busNames = {'Bus 1 (33 kV)', 'Bus 2 (33 kV)', 'Bus 3 (33 kV)', 'Bus 4 (11 kV)', 'Bus 5 (11 kV PCC)'};
vFields  = {'V_Bus1', 'V_Bus2', 'V_Bus3', 'V_Bus4', 'V_Bus5'};
iFields  = {'I_Bus1', 'I_Bus2', 'I_Bus3', 'I_Bus4', 'I_Bus5'};

harmOrders = [1, 5, 7, 11, 13];
maxHarm    = 50;  % Include harmonics up to 50th (2500 Hz) per IEEE 519

THD_V_before = zeros(1, 5); THD_V_after = zeros(1, 5);
THD_I_before = zeros(1, 5); THD_I_after = zeros(1, 5);

spec_V5_before = []; spec_V5_after = [];
spec_I5_before = []; spec_I5_after = [];
freqs_axis     = [];

for b = 1:5
    Vb = signals.(vFields{b});
    Ib = signals.(iFields{b});

    [THD_V_before(b), magV_bef, f_axis] = compute_fft_thd(Vb.time, Vb.signals.values(:,1), win_before, f0, maxHarm);
    [THD_V_after(b),  magV_aft, ~     ] = compute_fft_thd(Vb.time, Vb.signals.values(:,1), win_after,  f0, maxHarm);

    [THD_I_before(b), magI_bef, ~     ] = compute_fft_thd(Ib.time, Ib.signals.values(:,1), win_before, f0, maxHarm);
    [THD_I_after(b),  magI_aft, ~     ] = compute_fft_thd(Ib.time, Ib.signals.values(:,1), win_after,  f0, maxHarm);

    if b == 5
        freqs_axis     = f_axis;
        spec_V5_before = magV_bef;
        spec_V5_after  = magV_aft;
        spec_I5_before = magI_bef;
        spec_I5_after  = magI_aft;
    end
end

red_THD_V = ((THD_V_before - THD_V_after) ./ THD_V_before) * 100;
red_THD_I = ((THD_I_before - THD_I_after) ./ THD_I_before) * 100;

% Print Comprehensive Comparison Tables
fprintf('\n================================================================================\n');
fprintf(' TABLE 1: VOLTAGE & CURRENT THD COMPARISON ACROSS ALL 5 BUSES (Phase A)\n');
fprintf('================================================================================\n');
fprintf('%-19s | %9s %9s %8s | %9s %9s %8s\n', ...
    'Bus', 'V-THD Bef', 'V-THD Aft', 'V Red(%)', 'I-THD Bef', 'I-THD Aft', 'I Red(%)');
fprintf('--------------------------------------------------------------------------------\n');
for b = 1:5
    fprintf('%-19s | %8.2f%% %8.2f%% %7.2f%% | %8.2f%% %8.2f%% %7.2f%%\n', ...
        busNames{b}, THD_V_before(b), THD_V_after(b), red_THD_V(b), ...
        THD_I_before(b), THD_I_after(b), red_THD_I(b));
end
fprintf('================================================================================\n');

% Print Individual Harmonic Orders (1st, 5th, 7th, 11th, 13th) at Bus 5 PCC
fprintf('\n================================================================================\n');
fprintf(' TABLE 2: BUS 5 (11 kV PCC) INDIVIDUAL HARMONIC COMPONENTS (%% of Fundamental)\n');
fprintf('================================================================================\n');
fprintf('%-12s | %11s %11s | %11s %11s\n', ...
    'Harmonic', 'V_Bus5 Bef', 'V_Bus5 Aft', 'I_Bus5 Bef', 'I_Bus5 Aft');
fprintf('--------------------------------------------------------------------------------\n');
for h = harmOrders
    idx = find(abs(freqs_axis - h*f0) < 1e-6, 1);
    v1_b = spec_V5_before(abs(freqs_axis - f0) < 1e-6);
    v1_a = spec_V5_after(abs(freqs_axis - f0) < 1e-6);
    i1_b = spec_I5_before(abs(freqs_axis - f0) < 1e-6);
    i1_a = spec_I5_after(abs(freqs_axis - f0) < 1e-6);
    fprintf('h=%2d (%3dHz) | %10.2f%% %10.2f%% | %10.2f%% %10.2f%%\n', ...
        h, h*f0, ...
        100*spec_V5_before(idx)/v1_b, 100*spec_V5_after(idx)/v1_a, ...
        100*spec_I5_before(idx)/i1_b, 100*spec_I5_after(idx)/i1_a);
end
fprintf('================================================================================\n');

% Save MAT results
matPath = fullfile(outputDir, 'IEEE_5Bus_Results.mat');
save(matPath, 'signals', 'THD_V_before', 'THD_V_after', 'THD_I_before', 'THD_I_after', ...
    'red_THD_V', 'red_THD_I', 'freqs_axis', 'spec_V5_before', 'spec_V5_after', ...
    'spec_I5_before', 'spec_I5_after', 'C_filter', 'L_filter', 'R_filter', 'busNames');
fprintf('Saved numerical results to: %s\n', matPath);

%% ========================================================================
%  SECTION 6: GENERATE & SAVE COMPARISON GRAPHS
% =========================================================================
fprintf('\nGenerating comparison plots...\n');

% --- Figure 1: Three-Phase Voltage Waveforms (Before & After Filtering) ---
fig1 = figure('Name', 'Three-Phase Voltage Waveforms', 'Position', [100, 100, 1100, 720], 'Visible', 'off');
tV5 = signals.V_Bus5.time;
vV5 = signals.V_Bus5.signals.values / 1e3; % kV
tV1 = signals.V_Bus1.time;
vV1 = signals.V_Bus1.signals.values / 1e3; % kV

subplot(3,1,1);
idx1 = tV1 >= 0.19 & tV1 <= 0.31;
plot(tV1(idx1), vV1(idx1,:), 'LineWidth', 1.2);
xline(t_filter_on, '--k', 'Filter ON (0.25 s)', 'LineWidth', 1.4, 'LabelVerticalAlignment', 'bottom');
grid on; title('Bus 1 (33 kV) Three-Phase Voltage Waveforms');
ylabel('Voltage (kV)'); legend('Va', 'Vb', 'Vc', 'Location', 'northeast');

subplot(3,1,2);
idx5b = tV5 >= 0.19 & tV5 <= 0.25;
plot(tV5(idx5b), vV5(idx5b,:), 'LineWidth', 1.3);
grid on; title(sprintf('Bus 5 (11 kV PCC) Three-Phase Voltage BEFORE Filtering (THD = %.2f%%)', THD_V_before(5)));
ylabel('Voltage (kV)'); legend('Va', 'Vb', 'Vc', 'Location', 'northeast');

subplot(3,1,3);
idx5a = tV5 >= 0.44 & tV5 <= 0.50;
plot(tV5(idx5a), vV5(idx5a,:), 'LineWidth', 1.3);
grid on; title(sprintf('Bus 5 (11 kV PCC) Three-Phase Voltage AFTER Filtering (THD = %.2f%%)', THD_V_after(5)));
xlabel('Time (s)'); ylabel('Voltage (kV)'); legend('Va', 'Vb', 'Vc', 'Location', 'northeast');

saveas(fig1, fullfile(outputDir, 'Fig1_ThreePhase_Voltage_Waveforms.png'));

% --- Figure 2: Current Waveforms Before vs After Filtering (Bus 5 PCC) ---
fig2 = figure('Name', 'Current Waveforms Before vs After Filtering', 'Position', [100, 100, 1100, 720], 'Visible', 'off');
tI5 = signals.I_Bus5.time;
iI5 = signals.I_Bus5.signals.values;
tIf = signals.I_Filter.time;
iIf = signals.I_Filter.signals.values;

subplot(3,1,1);
idxIb = tI5 >= 0.19 & tI5 <= 0.25;
plot(tI5(idxIb), iI5(idxIb,:), 'LineWidth', 1.3);
grid on; title(sprintf('Bus 5 PCC Three-Phase Current BEFORE Filtering (THD = %.2f%%)', THD_I_before(5)));
ylabel('Current (A)'); legend('Ia', 'Ib', 'Ic', 'Location', 'northeast');

subplot(3,1,2);
idxIa = tI5 >= 0.44 & tI5 <= 0.50;
plot(tI5(idxIa), iI5(idxIa,:), 'LineWidth', 1.3);
grid on; title(sprintf('Bus 5 PCC Three-Phase Current AFTER Filtering (THD = %.2f%%)', THD_I_after(5)));
ylabel('Current (A)'); legend('Ia', 'Ib', 'Ic', 'Location', 'northeast');

subplot(3,1,3);
idxTr = tI5 >= 0.21 & tI5 <= 0.35;
plot(tI5(idxTr), iI5(idxTr,1), 'b', 'LineWidth', 1.4); hold on;
plot(tIf(idxTr), iIf(idxTr,1), 'r', 'LineWidth', 1.2);
xline(t_filter_on, '--k', 'Filter ON', 'LineWidth', 1.3);
grid on; title('Transient Response at Bus 5 (Phase A): Utility Current vs 5th-Harmonic Filter Current');
xlabel('Time (s)'); ylabel('Current (A)');
legend('I_{Bus5,A} (Utility PCC)', 'I_{Filter,A} (5th Harmonic Shunt)', 'Location', 'northeast');

saveas(fig2, fullfile(outputDir, 'Fig2_Current_Before_After_Filtering.png'));

% --- Figure 3: Harmonic Spectrum Before vs After Filtering (Bus 5 PCC) ---
fig3 = figure('Name', 'Harmonic Spectrum Before vs After Filtering', 'Position', [100, 100, 1100, 680], 'Visible', 'off');
h_plot = 1:25;
v_bef_pct = zeros(size(h_plot)); v_aft_pct = zeros(size(h_plot));
i_bef_pct = zeros(size(h_plot)); i_aft_pct = zeros(size(h_plot));

v1_b = spec_V5_before(abs(freqs_axis - f0) < 1e-6);
v1_a = spec_V5_after(abs(freqs_axis - f0) < 1e-6);
i1_b = spec_I5_before(abs(freqs_axis - f0) < 1e-6);
i1_a = spec_I5_after(abs(freqs_axis - f0) < 1e-6);

for idx_h = 1:numel(h_plot)
    h = h_plot(idx_h);
    k = find(abs(freqs_axis - h*f0) < 1e-6, 1);
    v_bef_pct(idx_h) = 100 * spec_V5_before(k) / v1_b;
    v_aft_pct(idx_h) = 100 * spec_V5_after(k)  / v1_a;
    i_bef_pct(idx_h) = 100 * spec_I5_before(k) / i1_b;
    i_aft_pct(idx_h) = 100 * spec_I5_after(k)  / i1_a;
end

subplot(2,1,1);
bar(h_plot(2:end), [v_bef_pct(2:end); v_aft_pct(2:end)]', 'grouped');
grid on; title('Bus 5 Voltage Harmonic Spectrum (Harmonic Orders 2 to 25, % of Fundamental)');
xlabel('Harmonic Order (h)'); ylabel('Magnitude (% of V_1)');
legend(sprintf('Before Filter (THD=%.2f%%)', THD_V_before(5)), ...
       sprintf('After Filter (THD=%.2f%%)',  THD_V_after(5)), 'Location', 'northeast');
xticks(h_plot(2:end));

subplot(2,1,2);
bar(h_plot(2:end), [i_bef_pct(2:end); i_aft_pct(2:end)]', 'grouped');
grid on; title('Bus 5 PCC Current Harmonic Spectrum (Harmonic Orders 2 to 25, % of Fundamental)');
xlabel('Harmonic Order (h)'); ylabel('Magnitude (% of I_1)');
legend(sprintf('Before Filter (THD=%.2f%%)', THD_I_before(5)), ...
       sprintf('After Filter (THD=%.2f%%)',  THD_I_after(5)), 'Location', 'northeast');
xticks(h_plot(2:end));

saveas(fig3, fullfile(outputDir, 'Fig3_Harmonic_Spectrum_Comparison.png'));

% --- Figure 4: THD Comparison Across All 5 Buses & % Reduction ---
fig4 = figure('Name', 'THD Comparison Across Buses', 'Position', [100, 100, 1100, 680], 'Visible', 'off');
xBus = 1:5;

subplot(2,2,1);
bar(xBus, [THD_V_before; THD_V_after]', 'grouped');
grid on; title('Voltage THD Comparison (Bus 1 - Bus 5)');
ylabel('Voltage THD (%)'); xticklabels({'Bus 1','Bus 2','Bus 3','Bus 4','Bus 5'});
legend('Before Filter', 'After Filter', 'Location', 'northwest');

subplot(2,2,2);
bar(xBus, [THD_I_before; THD_I_after]', 'grouped');
grid on; title('Current THD Comparison (Bus 1 - Bus 5)');
ylabel('Current THD (%)'); xticklabels({'Bus 1','Bus 2','Bus 3','Bus 4','Bus 5'});
legend('Before Filter', 'After Filter', 'Location', 'northwest');

subplot(2,2,3);
bV = bar(xBus, red_THD_V, 'FaceColor', [0.2 0.6 0.8]);
grid on; title('Percentage Reduction in Voltage THD');
ylabel('THD Reduction (%)'); xticklabels({'Bus 1','Bus 2','Bus 3','Bus 4','Bus 5'});
ylim([0 max(100, max(red_THD_V)*1.15)]);
text(bV.XEndPoints, bV.YEndPoints, compose('%.1f%%', red_THD_V), ...
    'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontWeight', 'bold');

subplot(2,2,4);
bI = bar(xBus, red_THD_I, 'FaceColor', [0.2 0.7 0.4]);
grid on; title('Percentage Reduction in Current THD');
ylabel('THD Reduction (%)'); xticklabels({'Bus 1','Bus 2','Bus 3','Bus 4','Bus 5'});
ylim([0 max(100, max(red_THD_I)*1.15)]);
text(bI.XEndPoints, bI.YEndPoints, compose('%.1f%%', red_THD_I), ...
    'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontWeight', 'bold');

saveas(fig4, fullfile(outputDir, 'Fig4_THD_Comparison_All_Buses.png'));
close([fig1, fig2, fig3, fig4]);

fprintf('All 4 comparison figures saved to: %s\n', outputDir);
fprintf('Project build and analysis completed successfully!\n');

%% ========================================================================
%  LOCAL HELPER FUNCTION: EXACT FFT HARMONIC SPECTRUM & IEEE 519 THD
% =========================================================================
function [thd_pct, mag_spectrum, f_axis] = compute_fft_thd(t, x, win, f0, maxHarm)
    % Extract exact integer-cycle window [win(1), win(2))
    idx = (t >= win(1)) & (t < win(2) - 1e-12);
    xw  = x(idx);
    tw  = t(idx);
    N   = numel(xw);
    dt  = mean(diff(tw));
    Fs  = 1 / dt;

    Y   = fft(xw);
    P2  = abs(Y / N);
    P1  = P2(1:floor(N/2)+1);
    if numel(P1) > 2
        P1(2:end-1) = 2 * P1(2:end-1);
    end
    f_axis = Fs * (0:floor(N/2)) / N;
    mag_spectrum = P1;

    % Fundamental & harmonics h = 2..maxHarm
    k1 = find(abs(f_axis - f0) < 1e-6, 1);
    if isempty(k1)
        [~, k1] = min(abs(f_axis - f0));
    end
    mag_fund = P1(k1);

    sum_sq = 0;
    for h = 2:maxHarm
        [~, kh] = min(abs(f_axis - h * f0));
        sum_sq = sum_sq + P1(kh)^2;
    end
    thd_pct = (sqrt(sum_sq) / mag_fund) * 100;
end
