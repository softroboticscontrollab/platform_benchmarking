function [b, calibration] = calibration_softLM(filename, limb)
% calibration_softLM
%
% Identify the linear pressure-to-equilibrium mapping
% for a selected limb of the PCC soft manipulator.
%
% Linear mapping:
%
%   q_eq = b1*p_plus + b2*p_minus
%
% The regression is constrained to pass through the origin.
%
% Inputs:
%   filename : experimental calibration CSV file
%   limb     : limb number (1 or 2)
%
% Outputs:
%   b           : 2x1 linear coefficients [rad/hPa]
%   calibration : structure containing calibration data,
%                 coefficients, metrics and source filename

%% ========================================================================
% CALIBRATION SETTINGS
% =========================================================================

p_min = 0;
p_max = 200;

dq_static_tol = 0.002;
min_hold_time = 5;
equilibrium_window = 2.0;
min_static_samples = 5;

exclude_zero_command = true;

pressure_tol = 2;
command_tol = 1e-6;

%% ========================================================================
% VALIDATE INPUTS
% =========================================================================

if ~ismember(limb,[1,2])
    error('Limb number must be 1 or 2.');
end

%% Locate calibration file

if ~isfile(filename)
    resolved_filename = which(filename);

    if isempty(resolved_filename)
        error('Calibration file not found: %s', filename);
    end

    filename = resolved_filename;
end

%% ========================================================================
% LOAD EXPERIMENTAL DATA
% =========================================================================

opts = detectImportOptions(filename, ...
    'NumHeaderLines',2, ...
    'VariableNamingRule','preserve');

data = readtable(filename,opts);

%% ========================================================================
% SELECT LIMB-SPECIFIC DATA COLUMNS
% =========================================================================

% Pressure channel indices:
%
% Limb 1: channels 0 and 1
% Limb 2: channels 2 and 3
%
% State indices:
%
% Limb 1: index 0
% Limb 2: index 1

pressure_idx1 = 2*(limb-1);
pressure_idx2 = pressure_idx1+1;

state_idx = limb-1;

p1_name = sprintf('MPRpressure_%d',pressure_idx1);
p2_name = sprintf('MPRpressure_%d',pressure_idx2);

q_name = sprintf('smoothed_q_%d',state_idx);
dq_name = sprintf('smoothed_dq_%d',state_idx);

u1_name = sprintf('u_t(%d)',pressure_idx1);
u2_name = sprintf('u_t(%d)',pressure_idx2);

required_columns = { ...
    'Test time', ...
    p1_name, ...
    p2_name, ...
    q_name, ...
    dq_name, ...
    u1_name, ...
    u2_name};

missing_columns = required_columns( ...
    ~ismember(required_columns, ...
    data.Properties.VariableNames));

if ~isempty(missing_columns)

    error('Missing CSV columns: %s', ...
        strjoin(missing_columns,', '));

end

%% ========================================================================
% EXTRACT DATA
% =========================================================================

time = data.("Test time");
time = time(:);
time = time-time(1);

% Measured pressures

p1_raw = data.(p1_name);
p2_raw = data.(p2_name);

% Measured states

q_meas = data.(q_name);
dq_meas = data.(dq_name);

% Commanded pressures

p1_cmd = data.(u1_name);
p2_cmd = data.(u2_name);

% Convert to column vectors

p1_raw = p1_raw(:);
p2_raw = p2_raw(:);

q_meas = q_meas(:);
dq_meas = dq_meas(:);

p1_cmd = p1_cmd(:);
p2_cmd = p2_cmd(:);

if length(time)<3
    error('Insufficient experimental data.');
end

%% ========================================================================
% PRESSURE BASELINE CORRECTION
% =========================================================================

zero_command_mask = ...
    abs(p1_cmd)<command_tol & ...
    abs(p2_cmd)<command_tol & ...
    isfinite(p1_raw) & ...
    isfinite(p2_raw);

if ~any(zero_command_mask)

    error(['No zero-command samples available ', ...
           'for limb %d pressure baseline.'],limb);

end

p1_zero = median( ...
    p1_raw(zero_command_mask),'omitnan');

p2_zero = median( ...
    p2_raw(zero_command_mask),'omitnan');

% Gauge-corrected measured pressures

p1 = p1_raw-p1_zero;
p2 = p2_raw-p2_zero;

%% ========================================================================
% VALID CALIBRATION DATA
% =========================================================================

% Perform regression in degrees, consistent with
% the previous QM calibration.

q_deg = rad2deg(q_meas);

valid_mask = ...
    isfinite(time) & ...
    isfinite(p1) & ...
    isfinite(p2) & ...
    isfinite(q_deg) & ...
    isfinite(dq_meas) & ...
    isfinite(p1_cmd) & ...
    isfinite(p2_cmd);

valid_mask = valid_mask & ...
    p1 >= (p_min-pressure_tol) & ...
    p1 <= (p_max+pressure_tol) & ...
    p2 >= (p_min-pressure_tol) & ...
    p2 <= (p_max+pressure_tol);

%% ========================================================================
% IDENTIFY PRESSURE-COMMAND PLATEAUS
% =========================================================================

command_change = [true; ...
    abs(diff(p1_cmd))>command_tol | ...
    abs(diff(p2_cmd))>command_tol];

plateau_id = cumsum(command_change);

unique_plateaus = unique(plateau_id);

num_plateaus = length(unique_plateaus);

%% ========================================================================
% EXTRACT EQUILIBRIUM POINTS
% =========================================================================

P1_eq = nan(num_plateaus,1);
P2_eq = nan(num_plateaus,1);
Q_eq = nan(num_plateaus,1);

plateau_valid = false(num_plateaus,1);

for k = 1:num_plateaus

    idx = find(plateau_id==unique_plateaus(k));

    if isempty(idx)
        continue;
    end

    p1_command = p1_cmd(idx(1));
    p2_command = p2_cmd(idx(1));

    % Exclude zero-command intervals

    if exclude_zero_command && ...
            abs(p1_command)<command_tol && ...
            abs(p2_command)<command_tol

        continue;

    end

    t_start = time(idx(1));
    t_end = time(idx(end));

    % Require settling and averaging time

    if (t_end-t_start)< ...
            (min_hold_time+equilibrium_window)

        continue;

    end

    % Final equilibrium window

    window_idx = idx( ...
        time(idx)>=(t_end-equilibrium_window) & ...
        time(idx)>=(t_start+min_hold_time));

    if length(window_idx)<min_static_samples
        continue;
    end

    if ~all(valid_mask(window_idx))
        continue;
    end

    if ~all(abs(dq_meas(window_idx))<=dq_static_tol)
        continue;
    end

    % One equilibrium observation per plateau

    P1_eq(k) = mean(p1(window_idx));
    P2_eq(k) = mean(p2(window_idx));
    Q_eq(k) = mean(q_deg(window_idx));

    plateau_valid(k) = true;

end

%% ========================================================================
% STATIC CALIBRATION DATA
% =========================================================================

P1_static = P1_eq(plateau_valid);
P2_static = P2_eq(plateau_valid);
Q_static = Q_eq(plateau_valid);

if length(Q_static)<3

    error(['Insufficient equilibrium points ', ...
           'for limb %d linear fitting.'],limb);

end

%% ========================================================================
% LINEAR LEAST-SQUARES REGRESSION
% =========================================================================

% Linear mapping through the origin:
%
% q_eq = gamma1*p1 + gamma2*p2

X_linear = [P1_static, P2_static];

% Ensure both coefficients are identifiable

if rank(X_linear)<2

    error(['Rank-deficient calibration data ', ...
           'for limb %d.'],limb);

end

% Linear coefficients [deg/hPa]

gamma_linear = X_linear\Q_static;

% Predicted equilibrium configurations

Q_linear_pred = X_linear*gamma_linear;

%% ========================================================================
% CALIBRATION METRICS
% =========================================================================

SS_res = sum((Q_static-Q_linear_pred).^2);

SS_tot = sum((Q_static-mean(Q_static)).^2);

if SS_tot>0
    R2_linear = 1-SS_res/SS_tot;
else
    R2_linear = NaN;
end

RMSE_linear = sqrt( ...
    mean((Q_static-Q_linear_pred).^2));

%% ========================================================================
% CONVERT COEFFICIENTS TO RADIANS
% =========================================================================

% Dynamics require radians.

b = deg2rad(gamma_linear(:));

%% ========================================================================
% STORE CALIBRATION RESULTS
% =========================================================================

calibration.filename = filename;
calibration.limb = limb;

calibration.gamma_deg = gamma_linear;
calibration.b_rad = b;

calibration.R2 = R2_linear;
calibration.RMSE_deg = RMSE_linear;

calibration.P1_static = P1_static;
calibration.P2_static = P2_static;

calibration.Q_static = Q_static;
calibration.Q_pred = Q_linear_pred;

calibration.num_plateaus = num_plateaus;
calibration.num_valid_plateaus = sum(plateau_valid);

calibration.p1_zero = p1_zero;
calibration.p2_zero = p2_zero;

end