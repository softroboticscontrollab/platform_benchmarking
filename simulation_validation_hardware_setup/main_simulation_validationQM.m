clear;
close all;
clc;

%% ========================================================================
% ADD PATHS
% =========================================================================

basedir = '..';

addpath(genpath(basedir));

if isfolder(fullfile(basedir,'.git'))
    rmpath(genpath(fullfile(basedir,'.git')));
end

addpath(genpath('../../helpers'));
addpath(genpath('../../plotting_soft'));
addpath(genpath('../../polyhedron_constraints'));

%% ========================================================================
% USER SETTINGS
% =========================================================================

filename = ...
    'data/ezloophw_self_stiffening_2026-11-12_modelcalib.csv';

% Maximum integration step [s]
dt = 0.001;

% PCC model parameters
c.m2 = 0.13;
c.m6 = 0.13;

c.k1 = 147.55762;
c.k2 = 253.56177;

c.damping = 5.0;

c.l1 = 0.122;
c.l2 = 0.122;

% Pressure-to-generalized-torque mapping
%
% IMPORTANT:
% These coefficients are illustrative and must eventually
% be replaced by calibrated values.

c.alpha = [1, -1, 0, 0;
           0,  0, 1, -1];

% Pressure range [hPa]
p_min = 0;
p_max = 200;

% Equilibrium extraction
dq_static_tol = 0.002;
min_hold_time = 5;
equilibrium_window = 2.0;
min_static_samples = 5;

exclude_zero_command = true;

pressure_tol = 2;
command_tol = 1e-6;

% Stiffness admissibility
qeq_threshold = deg2rad(2);
k_min = 0;

% Simulation
min_sim_samples = 5;
min_sim_duration = 0.5;
state_limit = 1e4;

% Progress counter settings
progress_interval = 5;

%% ========================================================================
% LOAD EXPERIMENTAL DATA
% =========================================================================

opts = detectImportOptions(filename, ...
    'NumHeaderLines',2, ...
    'VariableNamingRule','preserve');

data = readtable(filename,opts);

%% ========================================================================
% EXTRACT DATA
% =========================================================================

time = data.("Test time");
time = time(:);
time = time-time(1);

% Measured pressures
p1_raw = data.("MPRpressure_0");
p2_raw = data.("MPRpressure_1");

% Measured states
q1_meas = data.("smoothed_q_0");
dq1_meas = data.("smoothed_dq_0");

% Commanded pressures
p1_cmd = data.("u_t(0)");
p2_cmd = data.("u_t(1)");

% Convert to column vectors
p1_raw = p1_raw(:);
p2_raw = p2_raw(:);

q1_meas = q1_meas(:);
dq1_meas = dq1_meas(:);

p1_cmd = p1_cmd(:);
p2_cmd = p2_cmd(:);

% Optional second-limb measurements
q2_meas = nan(size(q1_meas));
dq2_meas = nan(size(q1_meas));

if ismember('smoothed_q_1',data.Properties.VariableNames)

    q2_meas = data.("smoothed_q_1");
    q2_meas = q2_meas(:);

end

if ismember('smoothed_dq_1',data.Properties.VariableNames)

    dq2_meas = data.("smoothed_dq_1");
    dq2_meas = dq2_meas(:);

end

N = length(time);

if N < 3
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

    error('No zero-command samples for pressure baseline.');

end

p1_zero = median(p1_raw(zero_command_mask),'omitnan');
p2_zero = median(p2_raw(zero_command_mask),'omitnan');

% Gauge-corrected measured pressures
p1 = p1_raw-p1_zero;
p2 = p2_raw-p2_zero;

%% ========================================================================
% VALID CALIBRATION DATA
% =========================================================================

% Original calibration uses degrees.
q_deg = rad2deg(q1_meas);

valid_mask = ...
    isfinite(time) & ...
    isfinite(p1) & ...
    isfinite(p2) & ...
    isfinite(q_deg) & ...
    isfinite(dq1_meas) & ...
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

% Preserve the original acquisition order.
% Repeated timestamps do not affect this segmentation.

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

P1_cmd_eq = nan(num_plateaus,1);
P2_cmd_eq = nan(num_plateaus,1);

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

    if ~all(abs(dq1_meas(window_idx))<=dq_static_tol)
        continue;
    end

    % One equilibrium observation per plateau
    P1_eq(k) = mean(p1(window_idx));
    P2_eq(k) = mean(p2(window_idx));
    Q_eq(k) = mean(q_deg(window_idx));

    P1_cmd_eq(k) = p1_command;
    P2_cmd_eq(k) = p2_command;

    plateau_valid(k) = true;

end

%% ========================================================================
% STATIC CALIBRATION DATA
% =========================================================================

P1_static = P1_eq(plateau_valid);
P2_static = P2_eq(plateau_valid);
Q_static = Q_eq(plateau_valid);

if length(Q_static)<6

    error('Insufficient equilibrium points for quadratic fitting.');

end

%% ========================================================================
% LINEAR LEAST-SQUARES REGRESSION
% =========================================================================

% Linear model:
% q_eq = gamma0 + gamma1*p1 + gamma2*p2

X_linear = [ ...
    P1_static, ...
    P2_static];

% Linear coefficients in degrees
gamma_linear = X_linear\Q_static;

% Predicted equilibrium configurations
Q_linear_pred = X_linear*gamma_linear;

% Linear fit metrics
SS_res_linear = sum((Q_static-Q_linear_pred).^2);
SS_tot_linear = sum((Q_static-mean(Q_static)).^2);

R2_linear = 1-SS_res_linear/SS_tot_linear;

RMSE_linear = sqrt(mean((Q_static-Q_linear_pred).^2));

%% ========================================================================
% QUADRATIC LEAST-SQUARES REGRESSION
% =========================================================================

X_quad = [ ...
    ones(length(Q_static),1), ...
    P1_static, ...
    P2_static, ...
    P1_static.^2, ...
    P1_static.*P2_static, ...
    P2_static.^2];

% Quadratic coefficients in degrees
beta_quad = X_quad\Q_static;

Q_quad_pred = X_quad*beta_quad;

SS_res_quad = sum((Q_static-Q_quad_pred).^2);
SS_tot = sum((Q_static-mean(Q_static)).^2);

if SS_tot<=0

    error('Equilibrium configuration has zero variance.');

end

R2_quad = 1-SS_res_quad/SS_tot;

RMSE_quad = sqrt(mean((Q_static-Q_quad_pred).^2));

% Dynamics require radians
c.beta = deg2rad(beta_quad);

%% ========================================================================
% INITIALIZE FULL-TRAJECTORY ARRAYS
% =========================================================================

% Full experimental trajectory
t_full = time;

q1_full_measured = q1_meas;

% Simulated values are inserted at their original sample indices.
%
% NaNs represent unsimulated regions.
%
% This avoids ambiguous timestamp matching when repeated
% timestamps are present in the experimental CSV.

q1_full_simulated = nan(N,1);

% Optional simulated velocity
dq1_full_simulated = nan(N,1);

% Simulation coverage mask
simulated_mask = false(N,1);

%% ========================================================================
% INITIALIZE PER-PLATEAU RESULTS
% =========================================================================

results = struct( ...
    'plateau_id',{}, ...
    'p1_command',{}, ...
    'p2_command',{}, ...
    'original_idx',{}, ...
    'time',{}, ...
    'q1_measured',{}, ...
    'q1_simulated',{}, ...
    'dq1_measured',{}, ...
    'dq1_simulated',{}, ...
    'rmse_deg',{}, ...
    'mae_deg',{}, ...
    'max_error_deg',{}, ...
    'equilibrium_error_deg',{}, ...
    'k1',{});

simulated_count = 0;

%% ========================================================================
% PROGRESS COUNTER INITIALIZATION
% =========================================================================

progress_timer = tic;

fprintf('\nSimulating pressure plateaus...\n');

%% ========================================================================
% SIMULATE EACH ADMISSIBLE PRESSURE PLATEAU
% =========================================================================

for k = 1:num_plateaus

    % --------------------------------------------------------------------
    % Progress counter
    % --------------------------------------------------------------------

    if k == 1 || mod(k,progress_interval) == 0

        progress_percent = 100*k/num_plateaus;
        elapsed_time = toc(progress_timer);

        fprintf(['\rPlateau %d/%d | %.1f%% complete | ' ...
                 'Elapsed: %.1f s | Successful: %d'], ...
            k,num_plateaus,progress_percent, ...
            elapsed_time,simulated_count);

    end

    % --------------------------------------------------------------------
    % Extract plateau
    % --------------------------------------------------------------------

    idx = find(plateau_id==unique_plateaus(k));

    if isempty(idx)
        continue;
    end

    p1_command = p1_cmd(idx(1));
    p2_command = p2_cmd(idx(1));

    % Skip zero-command intervals
    if exclude_zero_command && ...
            abs(p1_command)<command_tol && ...
            abs(p2_command)<command_tol

        continue;

    end

    % Only simulate plateaus with valid equilibrium observations
    if ~plateau_valid(k)
        continue;
    end

    %% Evaluate equilibrium mapping

    phi = [1;
           p1_command;
           p2_command;
           p1_command^2;
           p1_command*p2_command;
           p2_command^2];

    qeq_command = c.beta(:).'*phi;

    u_command = [p1_command;
                 p2_command;
                 0;
                 0];

    tau_command = c.alpha*u_command;

    % Avoid singular equilibrium denominator
    if ~isfinite(qeq_command) || ...
            abs(qeq_command)<qeq_threshold

        continue;

    end

    % Inferred stiffness
    k1_command = tau_command(1)/qeq_command;

    if ~isfinite(k1_command) || k1_command<=k_min
        continue;
    end

    %% Extract plateau measurements

    t_plateau = time(idx);

    q1_plateau = q1_meas(idx);
    dq1_plateau = dq1_meas(idx);

    q2_plateau = q2_meas(idx);
    dq2_plateau = dq2_meas(idx);

    p1_plateau = p1_cmd(idx);
    p2_plateau = p2_cmd(idx);

    %% Remove invalid samples for simulation only

    valid_sample = ...
        isfinite(t_plateau) & ...
        isfinite(q1_plateau) & ...
        isfinite(dq1_plateau) & ...
        isfinite(p1_plateau) & ...
        isfinite(p2_plateau);

    % Preserve original indices
    idx = idx(valid_sample);

    t_plateau = t_plateau(valid_sample);

    q1_plateau = q1_plateau(valid_sample);
    dq1_plateau = dq1_plateau(valid_sample);

    q2_plateau = q2_plateau(valid_sample);
    dq2_plateau = dq2_plateau(valid_sample);

    p1_plateau = p1_plateau(valid_sample);
    p2_plateau = p2_plateau(valid_sample);

    %% Remove non-increasing timestamps

    % Keep original order and only accept samples later
    % than the most recently retained timestamp.

    keep = false(size(t_plateau));

    last_time = -inf;

    for j = 1:length(t_plateau)

        if t_plateau(j)>last_time

            keep(j) = true;
            last_time = t_plateau(j);

        end

    end

    % Apply the same mask to original indices
    idx = idx(keep);

    t_plateau = t_plateau(keep);

    q1_plateau = q1_plateau(keep);
    dq1_plateau = dq1_plateau(keep);

    q2_plateau = q2_plateau(keep);
    dq2_plateau = dq2_plateau(keep);

    p1_plateau = p1_plateau(keep);
    p2_plateau = p2_plateau(keep);

    Ns = length(t_plateau);

    if Ns<min_sim_samples
        continue;
    end

    if (t_plateau(end)-t_plateau(1))<min_sim_duration
        continue;
    end

    %% Initial conditions

    theta1_0 = q1_plateau(1);
    dottheta1_0 = dq1_plateau(1);

    theta2_0 = 0;
    dottheta2_0 = 0;

    if isfinite(q2_plateau(1))
        theta2_0 = q2_plateau(1);
    end

    if isfinite(dq2_plateau(1))
        dottheta2_0 = dq2_plateau(1);
    end

    x0 = [theta1_0;
          theta2_0;
          dottheta1_0;
          dottheta2_0];

    %% Initialize simulation

    x_traj = nan(4,Ns);
    x_traj(:,1) = x0;

    simulation_failed = false;

    %% RK4 integration

    for j = 1:Ns-1

        % Commanded pressure input
        u_t = [p1_plateau(j);
               p2_plateau(j);
               0;
               0];

        % Verify stiffness remains admissible
        phi_t = [1;
                 u_t(1);
                 u_t(2);
                 u_t(1)^2;
                 u_t(1)*u_t(2);
                 u_t(2)^2];

        qeq_t = c.beta(:).'*phi_t;
        tau_t = c.alpha*u_t;

        if ~isfinite(qeq_t) || ...
                abs(qeq_t)<qeq_threshold

            simulation_failed = true;
            break;

        end

        k1_t = tau_t(1)/qeq_t;

        if ~isfinite(k1_t) || k1_t<=k_min

            simulation_failed = true;
            break;

        end

        % Time interval
        interval = t_plateau(j+1)-t_plateau(j);

        n_substeps = max(1,ceil(interval/dt));

        h = interval/n_substeps;

        x = x_traj(:,j);

        for s = 1:n_substeps

            [~,f1] = dynamics_softQM(x,c,u_t);

            [~,f2] = dynamics_softQM( ...
                x+0.5*h*f1,c,u_t);

            [~,f3] = dynamics_softQM( ...
                x+0.5*h*f2,c,u_t);

            [~,f4] = dynamics_softQM( ...
                x+h*f3,c,u_t);

            x = x+(h/6)*(f1+2*f2+2*f3+f4);

            if any(~isfinite(x)) || ...
                    any(abs(x)>state_limit)

                simulation_failed = true;
                break;

            end

        end

        if simulation_failed
            break;
        end

        x_traj(:,j+1) = x;

    end

    if simulation_failed
        continue;
    end

    %% Extract simulated states

    q1_sim = x_traj(1,:).';
    dq1_sim = x_traj(3,:).';

    %% Calculate plateau error metrics

    error_q1 = q1_sim-q1_plateau;

    rmse_deg = rad2deg( ...
        sqrt(mean(error_q1.^2)));

    mae_deg = rad2deg( ...
        mean(abs(error_q1)));

    max_error_deg = rad2deg( ...
        max(abs(error_q1)));

    %% Final equilibrium error

    equilibrium_mask = ...
        t_plateau >= ...
        (t_plateau(end)-equilibrium_window);

    qeq_simulated_deg = rad2deg( ...
        mean(q1_sim(equilibrium_mask)));

    qeq_measured_deg = Q_eq(k);

    equilibrium_error_deg = ...
        qeq_simulated_deg-qeq_measured_deg;

    %% Store results

    simulated_count = simulated_count+1;

    results(simulated_count).plateau_id = ...
        unique_plateaus(k);

    results(simulated_count).p1_command = ...
        p1_command;

    results(simulated_count).p2_command = ...
        p2_command;

    results(simulated_count).original_idx = idx;

    results(simulated_count).time = ...
        t_plateau-t_plateau(1);

    results(simulated_count).q1_measured = ...
        q1_plateau;

    results(simulated_count).q1_simulated = ...
        q1_sim;

    results(simulated_count).dq1_measured = ...
        dq1_plateau;

    results(simulated_count).dq1_simulated = ...
        dq1_sim;

    results(simulated_count).rmse_deg = ...
        rmse_deg;

    results(simulated_count).mae_deg = ...
        mae_deg;

    results(simulated_count).max_error_deg = ...
        max_error_deg;

    results(simulated_count).equilibrium_error_deg = ...
        equilibrium_error_deg;

    results(simulated_count).k1 = ...
        k1_command;

    %% Insert simulation into full trajectory

    % Direct index assignment avoids repeated-timestamp ambiguity.

    q1_full_simulated(idx) = q1_sim;

    dq1_full_simulated(idx) = dq1_sim;

    simulated_mask(idx) = true;

end

%% ========================================================================
% PROGRESS COUNTER COMPLETION
% =========================================================================

fprintf(['\rPlateau %d/%d | 100.0%% complete | ' ...
         'Elapsed: %.1f s | Successful: %d\n'], ...
    num_plateaus,num_plateaus, ...
    toc(progress_timer),simulated_count);

%% ========================================================================
% OVERALL TRAJECTORY ERROR
% =========================================================================

% Only compare samples with both simulated and measured q1.
%
% The overall RMSE is sample-weighted across all successfully
% simulated plateaus, rather than the average of plateau RMSEs.

comparison_mask = ...
    simulated_mask & ...
    isfinite(q1_full_simulated) & ...
    isfinite(q1_full_measured);

if ~any(comparison_mask)

    error('No admissible pressure plateaus could be simulated.');

end

q1_error_full = ...
    q1_full_simulated(comparison_mask) - ...
    q1_full_measured(comparison_mask);

% Whole-trajectory metrics
RMSE_full_deg = rad2deg( ...
    sqrt(mean(q1_error_full.^2)));

MAE_full_deg = rad2deg( ...
    mean(abs(q1_error_full)));

MAX_error_full_deg = rad2deg( ...
    max(abs(q1_error_full)));

% Coverage
num_compared = sum(comparison_mask);

num_measured = sum( ...
    isfinite(q1_full_measured) & isfinite(time));

coverage_percent = ...
    100*num_compared/num_measured;

%% ========================================================================
% PLATEAU ERROR METRICS
% =========================================================================

P1 = [results.p1_command].';
P2 = [results.p2_command].';

RMSE = [results.rmse_deg].';
MAE = [results.mae_deg].';

EQ_error = [results.equilibrium_error_deg].';

% Maximum plateau RMSE
[RMSE_max,idx_max] = max(RMSE);

% Minimum plateau RMSE
[RMSE_min,idx_min] = min(RMSE);

% Mean plateau RMSE (each plateau weighted equally)
RMSE_mean = mean(RMSE);

%% ========================================================================
% LINEAR MAPPING CALIBRATION OUTPUT
% =========================================================================

fprintf('\n');
fprintf('====================================================\n');
fprintf('LINEAR MAPPING CALIBRATION\n');
fprintf('====================================================\n');

fprintf('\nLinear coefficients (degrees):\n\n');

fprintf('gamma1 = % .9f\n',gamma_linear(1));
fprintf('gamma2 = % .9f\n',gamma_linear(2));

fprintf('\nR^2               = %.6f\n',R2_linear);
fprintf('Calibration RMSE  = %.4f deg\n',RMSE_linear);

%% ========================================================================
% COMPACT COMMAND WINDOW OUTPUT
% =========================================================================

fprintf('\n');
fprintf('====================================================\n');
fprintf('QUADRATIC MAPPING CALIBRATION\n');
fprintf('====================================================\n');

fprintf('\nQuadratic coefficients (degrees):\n\n');

fprintf('beta0 = % .9f\n',beta_quad(1));
fprintf('beta1 = % .9f\n',beta_quad(2));
fprintf('beta2 = % .9f\n',beta_quad(3));
fprintf('beta3 = % .9f\n',beta_quad(4));
fprintf('beta4 = % .9f\n',beta_quad(5));
fprintf('beta5 = % .9f\n',beta_quad(6));

fprintf('\nR^2               = %.6f\n',R2_quad);
fprintf('Calibration RMSE  = %.4f deg\n',RMSE_quad);

fprintf('\n');
fprintf('====================================================\n');
fprintf('DYNAMIC MODEL VALIDATION\n');
fprintf('====================================================\n');

fprintf('\nWhole-trajectory RMSE = %.4f deg\n', ...
    RMSE_full_deg);

fprintf('Whole-trajectory MAE  = %.4f deg\n', ...
    MAE_full_deg);

fprintf('Maximum absolute error = %.4f deg\n', ...
    MAX_error_full_deg);

fprintf('\nMean plateau RMSE = %.4f deg\n',RMSE_mean);

fprintf('\nMaximum plateau RMSE = %.4f deg\n',RMSE_max);
fprintf('  p1 = %.1f hPa\n',P1(idx_max));
fprintf('  p2 = %.1f hPa\n',P2(idx_max));

fprintf('\nMinimum plateau RMSE = %.4f deg\n',RMSE_min);
fprintf('  p1 = %.1f hPa\n',P1(idx_min));
fprintf('  p2 = %.1f hPa\n',P2(idx_min));

fprintf('\n');
fprintf('====================================================\n');
fprintf('SIMULATION COVERAGE\n');
fprintf('====================================================\n');

fprintf('\nSimulated plateaus = %d / %d\n', ...
    simulated_count,num_plateaus);

fprintf('Compared samples  = %d / %d\n', ...
    num_compared,num_measured);

fprintf('Trajectory coverage = %.2f%%\n', ...
    coverage_percent);

fprintf('\n');

%% ========================================================================
% CREATE VALIDATION TABLE
% =========================================================================

% Table is retained in the MATLAB workspace but is not
% printed automatically to the Command Window.

validation_table = table( ...
    P1,P2,RMSE,MAE,EQ_error, ...
    'VariableNames', ...
    {'p1_command', ...
     'p2_command', ...
     'RMSE_deg', ...
     'MAE_deg', ...
     'EquilibriumError_deg'});

%% ========================================================================
% FIGURE 1: FULL EXPERIMENTAL VS SIMULATED TRAJECTORY
% =========================================================================

sim_plot = figure( ...
    'Color','w', ...
    'Name','Full QM Model Validation');

tiledlayout(2,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');

% -------------------------------------------------------------------------
% Plot 1: Measured and simulated q1
% -------------------------------------------------------------------------

ax1 = nexttile;

plot(t_full,rad2deg(q1_full_measured), ...
    'k','LineWidth',1.4);

hold on;

plot(t_full,rad2deg(q1_full_simulated), ...
    'r--','LineWidth',1.4);

ylabel('$q_1$ (deg)', ...
    'Interpreter','latex', ...
    'FontSize',12);

title('Experimental vs Simulated Configuration', ...
    'FontSize',14);

legend( ...
    'Experimental', ...
    'Simulated', ...
    'Location','best');

grid on;
box off;

% -------------------------------------------------------------------------
% Plot 2: Commanded pressures
% -------------------------------------------------------------------------

ax2 = nexttile;

plot(time,p1_cmd, ...
    'b','LineWidth',1.2);

hold on;

plot(time,p2_cmd, ...
    'r','LineWidth',1.2);

xlabel('Time (s)', ...
    'FontSize',12);

ylabel('Pressure (hPa)', ...
    'FontSize',12);

legend( ...
    '$p_1^+$', ...
    '$p_1^-$', ...
    'Interpreter','latex', ...
    'Location','best');

grid on;
box off;

linkaxes([ax1,ax2],'x');

%% ========================================================================
% FIGURE 2: DYNAMIC RMSE ACROSS PRESSURE COMBINATIONS
% =========================================================================

p1_levels = unique(P1);
p2_levels = unique(P2);

RMSE_grid = nan(length(p2_levels),length(p1_levels));

for i = 1:length(p1_levels)

    for j = 1:length(p2_levels)

        mask = ...
            abs(P1-p1_levels(i))<command_tol & ...
            abs(P2-p2_levels(j))<command_tol;

        if any(mask)

            RMSE_grid(j,i) = mean(RMSE(mask));

        end

    end

end

figure('Color','w','Name','Dynamic RMSE Map');

h = imagesc(p1_levels,p2_levels,RMSE_grid);

set(h,'AlphaData',~isnan(RMSE_grid));

set(gca,'YDir','normal');

xlabel('$p_1^+$ (hPa)', ...
    'Interpreter','latex');

ylabel('$p_1^-$ (hPa)', ...
    'Interpreter','latex');

title('Dynamic RMSE Across Pressure Combinations');

cb = colorbar;
cb.Label.String = 'RMSE (deg)';

colormap(parula);

axis tight;
box off;

%% ========================================================================
% FIGURE 3: EQUILIBRIUM ERROR ACROSS PRESSURE COMBINATIONS
% =========================================================================

EQ_grid = nan(length(p2_levels),length(p1_levels));

for i = 1:length(p1_levels)

    for j = 1:length(p2_levels)

        mask = ...
            abs(P1-p1_levels(i))<command_tol & ...
            abs(P2-p2_levels(j))<command_tol;

        if any(mask)

            EQ_grid(j,i) = mean(EQ_error(mask));

        end

    end

end

figure('Color','w','Name','Equilibrium Error Map');

h = imagesc(p1_levels,p2_levels,EQ_grid);

set(h,'AlphaData',~isnan(EQ_grid));

set(gca,'YDir','normal');

xlabel('$p_1^+$ (hPa)', ...
    'Interpreter','latex');

ylabel('$p_1^-$ (hPa)', ...
    'Interpreter','latex');

title('Simulated Equilibrium Error');

cb = colorbar;
cb.Label.String = 'Simulation - Experiment (deg)';

colormap(parula);

axis tight;
box off;

%% ========================================================================
% FIGURE 4: QUADRATIC CALIBRATION SURFACE
% =========================================================================

p1_range = linspace(p_min,p_max,50);
p2_range = linspace(p_min,p_max,50);

[P1_grid,P2_grid] = meshgrid(p1_range,p2_range);

Q_grid = ...
    beta_quad(1) ...
    + beta_quad(2)*P1_grid ...
    + beta_quad(3)*P2_grid ...
    + beta_quad(4)*P1_grid.^2 ...
    + beta_quad(5)*P1_grid.*P2_grid ...
    + beta_quad(6)*P2_grid.^2;

figure('Color','w','Name','Quadratic Static Model');

hold on;

h_data = scatter3( ...
    P1_static,P2_static,Q_static, ...
    20,'b','filled');

h_fit = surf( ...
    P1_grid,P2_grid,Q_grid, ...
    'FaceAlpha',0.35, ...
    'EdgeColor','none');

xlabel('$p_1$ (hPa)', ...
    'Interpreter','latex');

ylabel('$p_2$ (hPa)', ...
    'Interpreter','latex');

zlabel('$q_1$ (deg)', ...
    'Interpreter','latex');

title(sprintf( ...
    'Quadratic Static Model, $R^2=%.4f$',R2_quad), ...
    'Interpreter','latex');

legend([h_data,h_fit], ...
    {'Equilibrium measurements','Quadratic fit'}, ...
    'Interpreter','latex', ...
    'Location','best');

grid on;
box off;
view(3);

%% ========================================================================
% END
% =========================================================================
