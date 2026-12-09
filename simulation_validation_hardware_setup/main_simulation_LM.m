clear;
close all;
clc;

%% ========================================================================
% ADD PATHS
% =========================================================================

basedir = '..';

addpath(genpath(basedir));
addpath('../soft_plotting_code/self_stiffening/data');

if isfolder(fullfile(basedir,'.git'))
    rmpath(genpath(fullfile(basedir,'.git')));
end

addpath(genpath('../../helpers'));
addpath(genpath('../../plotting_soft'));
addpath(genpath('../../polyhedron_constraints'));

%% ========================================================================
% USER SETTINGS
% =========================================================================

% Simulation duration [s]
tmax = 20;

% Maximum integration step [s]
dt = 0.0001;

% Control update period [s]
dt_control = dt;                  % idealized simulation 
%dt_control = 0.1;                  % hardware-representative simulation

% Plotting frequency [Hz]
plot_freq = 1000;

% Numerical stability limit
state_limit = 1e4;

% Progress counter interval [s]
progress_interval = 1;

% Generate robot animation
generate_video = false;

% Control mode:
%
% 0: Nominal control without CBF
% 1: CBF with prescribed stiffness (future)
% 2: CBF with variable stiffness   (future)

control_mode = 0;

% Nominal trajectory:
%
% 1: Constant actuation, variable stiffness
% 2: Constant equilibrium pose, variable stiffness
% 3: Continuous actuation and stiffness trajectories

trajectory_type = 3;

% Direction of Movement: 
%
% +1: Positive Bending 
% -1: Negative Bending 

c.realizable_direction = 1;

%% ========================================================================
% EXPERIMENTAL CALIBRATION DATASETS
% =========================================================================

% First limb calibration dataset

filename_limb1 = ...
    'ezloophw_self_stiffening_2026-11-12_modelcalib.csv';

% Second limb calibration dataset
% Populate once experimental characterization is completed.

filename_limb2 = '';

% Enable variable stiffness for each limb

c.variable_stiffness = [true;
                        false];

% Store dataset filenames

c.calibration_files = {filename_limb1;
                       filename_limb2};

%% Calibration options

fit_alpha = [false;false];

c.alpha = [1 -1  0  0;
           0  0  1 -1];

%% ========================================================================
% PCC MODEL PARAMETERS
% =========================================================================

% Mass parameters

c.m2 = 0.13;
c.m6 = 0.13;

% Previously identified constant stiffness parameters

c.k1 = 147.55762;
c.k2 = 253.56177;

% Damping

c.damping = 5.0;

% Limb lengths [m]

c.l1 = 0.122;
c.l2 = 0.122;

% Additional parameters

c.g = 9.81;
c.tol = state_limit;

% Constant stiffness vector

c.z_constant = [c.k1;
                c.k2];

%% ========================================================================
% PRESSURE-TO-GENERALIZED-ACTUATION MAPPING
% =========================================================================

% Illustrative coefficients retained from QM simulation.
% Replace with calibrated coefficients when available.

c.alpha = [1, -1, 0,  0;
           0,  0, 1, -1];

% Pressure limits [hPa]

c.p_min = 0;
c.p_max = 200;

%% ========================================================================
% LINEAR MAPPING CALIBRATION
% =========================================================================

% Linear equilibrium mapping:
%
% q_eq = B*u
%
% B = [b11, b12,   0,   0;
%        0,   0, b23, b24]
%
% NaN entries indicate unidentified coefficients.

c.B = [NaN, NaN,   0,   0;
         0,   0, NaN, NaN];

calibration = cell(2,1);

for limb = 1:2

    if c.variable_stiffness(limb)

        filename = c.calibration_files{limb};

        if isempty(filename)

            error(['Variable stiffness enabled for limb %d ', ...
                   'without a calibration dataset.'],limb);

        end

        % Identify linear coefficients

        [b,calibration{limb}] = ...
                calibration_softLM( ...
                    filename,limb,c,fit_alpha(limb));
            
        pressure_indices = (2*limb-1):(2*limb);
            
        c.B(limb,pressure_indices) = b(:).';
            
            if calibration{limb}.alpha_fitted
            
                c.alpha(limb,pressure_indices) = ...
                    calibration{limb}.alpha(:).';
            
            end

    end

end

%% ========================================================================
% CALIBRATION COMMAND WINDOW OUTPUT
% =========================================================================

fprintf('\n');
fprintf('====================================================\n');
fprintf('LINEAR MAPPING CALIBRATION\n');
fprintf('====================================================\n');

for limb = 1:2

    fprintf('\nLimb %d\n',limb);

    if c.variable_stiffness(limb)

        cal = calibration{limb};

        fprintf('Dataset: %s\n',cal.filename);

        fprintf('gamma1 = % .9f deg/hPa\n', ...
            cal.gamma_deg(1));

        fprintf('gamma2 = % .9f deg/hPa\n', ...
            cal.gamma_deg(2));

        fprintf('R^2    = %.6f\n',cal.R2);

        fprintf('RMSE   = %.4f deg\n',cal.RMSE_deg);

        fprintf('Valid plateaus = %d / %d\n', ...
            cal.num_valid_plateaus, ...
            cal.num_plateaus);

    else

        fprintf('Constant stiffness model\n');

        fprintf('Stiffness = %.6f\n', ...
            c.z_constant(limb));

    end

end

fprintf('\n');

%% ========================================================================
% ENVIRONMENT PARAMETERS
% =========================================================================

% Maximum allowable interaction force [N]

c.F_max = 0.16;

% Environmental stiffness

c.k_env = 11.16;

% Existing CBF parameters

c.aE = 0.2;
c.bE = 0.2;
c.gam = 0.2;

% Environmental geometry

V = [0.35,  0.0322;
     0,     0.159627;
     0,    -0.1963;
     0.35,  0.00577];

% Safety constraints

[H,h] = computeSafetyConstraints(V);

%% ========================================================================
% NOMINAL TRAJECTORY PARAMETERS
% =========================================================================

c.trajectory_type = trajectory_type;

% -------------------------------------------------------------------------
% Trajectory 1:
% Constant generalized actuation, variable stiffness
% -------------------------------------------------------------------------

%c.v_constant = [60; 0];

q2_eq = deg2rad(10);

c.v_constant = [60; c.k2*q2_eq];

% -------------------------------------------------------------------------
% Trajectory 2:
% Constant equilibrium pose, variable stiffness
% -------------------------------------------------------------------------

c.q_eq_des = [deg2rad(30); q2_eq];

% -------------------------------------------------------------------------
% Stepwise stiffness parameters for trajectories 1 and 2
% -------------------------------------------------------------------------

% Each row corresponds to a limb.
% Each column corresponds to a stiffness plateau.

c.z_step_values = [100, 150, 200, 250; c.k2, c.k2, c.k2, c.k2];

% Duration of each stiffness plateau [s]

c.z_step_duration = 5;

% -------------------------------------------------------------------------
% Trajectory 3:
% Continuous generalized actuation
% -------------------------------------------------------------------------

c.v_amplitude = [40; 30];

c.v_period = [20; 10];

c.v_offset = [60; 50];

c.v_phase = [0; 0];

% -------------------------------------------------------------------------
% Trajectory 3:
% Continuous stiffness
% -------------------------------------------------------------------------

c.z_nominal = [c.k1; c.k2];

c.z_amplitude = [75; 0];

c.z_period = [10; 10];

c.z_phase = [0; 0];

%% ========================================================================
% CONSTANT STIFFNESS EQUALITY CONSTRAINTS
% =========================================================================

% These constraints will be used by the future CBF-QP.
%
% Aeq*w = beq
%
% For the current configuration:
%
% Aeq = [0 0 0 1]
% beq = c.k2

Aeq = zeros(0,4);
beq = zeros(0,1);

for limb = 1:2

    if ~c.variable_stiffness(limb)

        Aeq_row = zeros(1,4);

        Aeq_row(2+limb) = 1;

        Aeq = [Aeq; Aeq_row];

        beq = [beq; c.z_constant(limb)];

    end

end

c.Aeq = Aeq;
c.beq = beq;

%% ========================================================================
% INITIAL CONDITIONS
% =========================================================================

theta1_0 = 0.01;
theta2_0 = 0.01;

dottheta1_0 = 0;
dottheta2_0 = 0;

x0 = [theta1_0;
      theta2_0;
      dottheta1_0;
      dottheta2_0];
% 
% x0 = [theta1_0;
%       q2_eq;
%       dottheta1_0;
%       dottheta2_0];

% For trajectory 2, initialize at the desired equilibrium
% configuration to verify that the pose remains constant
% while stiffness changes.

%% Realizable nominal trajectory parameters

feasibility = load( ...
    'environment_feasibilityLM_results.mat', ...
    'convex','q2_fixed');

c.convex = feasibility.convex;

% Simulation duration
c.realizable_duration = tmax;

% Stepwise trajectory parameters
c.z_step_duration = 5;
c.realizable_num_steps = 4;

% Fraction of available stiffness authority
c.realizable_rho_max = 0.95;

% Initial equilibrium configuration of limb 2
c.realizable_q2_fixed = feasibility.q2_fixed;

% Provisional target for limb 2
c.realizable_q2_target = deg2rad(30);

% Provisional pressure limit for uncalibrated limb
c.realizable_p_max = 200;

% Enable variable stiffness for characterized limbs
c.variable_stiffness = ...
    ~cellfun(@isempty,c.convex(:));

c.z_constant = [c.k1;c.k2];

B = c.convex{1};

sigma = c.realizable_direction;

switch c.trajectory_type

    case 1

        x0 = [sigma*B.q_min;
              c.realizable_q2_fixed;
              0;
              0];

    case 2

        x0 = [sigma*B.q_contact;
              c.realizable_q2_fixed;
              0;
              0];

    case 3

        x0 = [sigma*B.q_min;
              c.realizable_q2_fixed;
              0;
              0];

end

%% ========================================================================
% SIMULATION TIME
% =========================================================================

if dt <= 0 || dt_control <= 0 || tmax <= 0

    error('Simulation timing parameters must be positive.');

end

% Number of integration steps

n = round(tmax/dt);

if abs(n*dt-tmax)>1e-9

    error('tmax must be an integer multiple of dt.');

end

% Number of integration steps per control update

control_steps = round(dt_control/dt);

if control_steps < 1 || ...
        abs(control_steps*dt-dt_control)>1e-9

    error('dt_control must be an integer multiple of dt.');

end

% Simulation time vector

t_vec_sim = (0:n)*dt;

% Progress counter

progress_steps = max(1, ...
    round(progress_interval/dt));

%% ========================================================================
% INITIALIZE SIMULATION ARRAYS
% =========================================================================

% State trajectory
%
% x = [q1; q2; dq1; dq2]

x_traj = nan(4,n+1);

x_traj(:,1) = x0;

% Nominal transformed control input
%
% w_nom = [v1_nom; v2_nom; z1_nom; z2_nom]

w_nom_traj = nan(4,n+1);

% Applied transformed control input
%
% w = [v1; v2; z1; z2]

w_traj = nan(4,n+1);

% Instantaneous equilibrium trajectory

q_eq_traj = nan(2,n+1);

% Initialize control inputs

w_nom = zeros(4,1);
w_t = zeros(4,1);

%% ========================================================================
% SIMULATION
% =========================================================================

fprintf('====================================================\n');
fprintf('LM DYNAMIC SIMULATION\n');
fprintf('====================================================\n\n');

progress_timer = tic;

for k = 1:n

    %% Current time and state

    t = t_vec_sim(k);

    x = x_traj(:,k);

    %% Progress counter

    if k == 1 || mod(k-1,progress_steps)==0

        progress_percent = 100*(k-1)/n;

        fprintf(['\rTime: %.2f / %.2f s | ' ...
                 '%.1f%% complete | Elapsed: %.1f s'], ...
                 t,tmax,progress_percent, ...
                 toc(progress_timer));

    end

    %% ====================================================================
    % CONTROL UPDATE
    % =====================================================================

    if mod(k-1,control_steps)==0

        % Generate nominal control input

        w_nom = w_nominal_trajectoryLM_realizable(t,c);

        % Select control mode

        switch control_mode

            case 0

                % Nominal control without CBF

                w_t = w_nom;

            case 1

                % Future CBF implementation:
                % Optimize v while prescribing z.

                error(['Prescribed-stiffness CBF ', ...
                       'has not yet been implemented.']);

            case 2

                % Future CBF implementation:
                % Optimize v and variable stiffness z.

                error(['Variable-stiffness CBF ', ...
                       'has not yet been implemented.']);

            otherwise

                error('Invalid control mode.');

        end

        % Verify constant stiffness constraints

        if ~isempty(c.Aeq)

            equality_error = c.Aeq*w_t-c.beq;

            if any(abs(equality_error)>1e-8)

                error(['Constant stiffness constraint ', ...
                       'violated at t = %.4f s.'],t);

            end

        end

        % Verify control input

        if any(~isfinite(w_t))

            error('Non-finite control input at t = %.4f s.',t);

        end

        % Verify positive stiffness

        if any(w_t(3:4)<=0)

            error('Non-positive stiffness at t = %.4f s.',t);

        end

    end

    %% Store nominal and applied control inputs

    w_nom_traj(:,k) = w_nom;

    w_traj(:,k) = w_t;

    %% Instantaneous equilibrium configuration
    %
    % K(z)*q_eq = v
    %
    % q_eq = v./z

    q_eq_traj(:,k) = ...
        w_t(1:2)./w_t(3:4);

    %% ====================================================================
    % FOURTH-ORDER RUNGE-KUTTA INTEGRATION
    % =====================================================================

    % The control input is held constant between
    % controller updates (zero-order hold).

    [~,f1] = dynamics_softLM( ...
        x,c,w_t);

    [~,f2] = dynamics_softLM( ...
        x+0.5*dt*f1,c,w_t);

    [~,f3] = dynamics_softLM( ...
        x+0.5*dt*f2,c,w_t);

    [~,f4] = dynamics_softLM( ...
        x+dt*f3,c,w_t);

    x_next = x+(dt/6)*( ...
        f1+2*f2+2*f3+f4);

    %% Numerical stability check

    if any(~isfinite(x_next)) || ...
            any(abs(x_next)>state_limit)

        error(['Numerical instability detected ', ...
               'at t = %.4f s.'],t);

    end

    %% Store next state

    x_traj(:,k+1) = x_next;

end

%% ========================================================================
% COMPLETE CONTROL TRAJECTORIES
% =========================================================================

% The final sample represents the last applied
% zero-order-held control input.

w_nom_traj(:,end) = w_nom_traj(:,end-1);

w_traj(:,end) = w_traj(:,end-1);

q_eq_traj(:,end) = q_eq_traj(:,end-1);

fprintf(['\rTime: %.2f / %.2f s | ' ...
         '100.0%% complete | Elapsed: %.1f s\n'], ...
         tmax,tmax,toc(progress_timer));

%% ========================================================================
% EXTRACT SIMULATION RESULTS
% =========================================================================

% Manipulator configuration [rad]

q_traj = x_traj(1:2,:);

% Manipulator velocity [rad/s]

dq_traj = x_traj(3:4,:);

% Generalized actuation

v_traj = w_traj(1:2,:);

% Manipulator stiffness

z_traj = w_traj(3:4,:);

% Nominal generalized actuation

v_nom_traj = w_nom_traj(1:2,:);

% Nominal stiffness

z_nom_traj = w_nom_traj(3:4,:);

%% ========================================================================
% END-EFFECTOR POSITION
% =========================================================================

q1 = q_traj(1,:);
q2 = q_traj(2,:);

% PCC kinematic terms:
%
% S(q) = sin(q)/q
% C(q) = (1-cos(q))/q
%
% Taylor expansions are used near q = 0 to avoid
% singularities and numerical cancellation.

S1 = ones(size(q1));
C1 = zeros(size(q1));

S2 = ones(size(q2));
C2 = zeros(size(q2));

small_angle_tol = 1e-4;

%% First limb

mask1 = abs(q1)>=small_angle_tol;

S1(mask1) = sin(q1(mask1))./q1(mask1);

C1(mask1) = ...
    (1-cos(q1(mask1)))./q1(mask1);

S1(~mask1) = ...
    1-q1(~mask1).^2/6+q1(~mask1).^4/120;

C1(~mask1) = ...
    q1(~mask1)/2-q1(~mask1).^3/24;

%% Second limb

mask2 = abs(q2)>=small_angle_tol;

S2(mask2) = sin(q2(mask2))./q2(mask2);

C2(mask2) = ...
    (1-cos(q2(mask2)))./q2(mask2);

S2(~mask2) = ...
    1-q2(~mask2).^2/6+q2(~mask2).^4/120;

C2(~mask2) = ...
    q2(~mask2)/2-q2(~mask2).^3/24;

%% End of first limb

x_limb1 = c.l1*S1;

y_limb1 = c.l1*C1;

%% End of second limb

x_r = x_limb1+c.l2*( ...
    cos(q1).*S2-sin(q1).*C2);

y_r = y_limb1+c.l2*( ...
    sin(q1).*S2+cos(q1).*C2);

% End-effector trajectory

p_ee_traj = [x_r;
             y_r];

%% ========================================================================
% DOWNSAMPLE FOR PLOTTING
% =========================================================================

plot_steps = max(1,round(1/(plot_freq*dt)));

plot_idx = 1:plot_steps:n+1;

% Ensure final simulation sample is included

if plot_idx(end)~=n+1

    plot_idx = [plot_idx,n+1];

end

t_plot = t_vec_sim(plot_idx);

q_plot = q_traj(:,plot_idx);

dq_plot = dq_traj(:,plot_idx);

v_plot = v_traj(:,plot_idx);

z_plot = z_traj(:,plot_idx);

q_eq_plot = q_eq_traj(:,plot_idx);

p_ee_plot = p_ee_traj(:,plot_idx);

%% ========================================================================
% SIMULATION SUMMARY
% =========================================================================

fprintf('\n');
fprintf('====================================================\n');
fprintf('SIMULATION RESULTS\n');
fprintf('====================================================\n');

for limb = 1:2

    fprintf('\nLimb %d\n',limb);

    fprintf('Configuration range = [%.3f, %.3f] deg\n', ...
        rad2deg(min(q_traj(limb,:))), ...
        rad2deg(max(q_traj(limb,:))));

    fprintf('Actuation range     = [%.3f, %.3f]\n', ...
        min(v_traj(limb,:)), ...
        max(v_traj(limb,:)));

    fprintf('Stiffness range     = [%.3f, %.3f]\n', ...
        min(z_traj(limb,:)), ...
        max(z_traj(limb,:)));

end

fprintf('\n');

%% ========================================================================
% PLOTTING SETTINGS
% =========================================================================

axisFont = 10;
labelFont = 12;
legendFont = 10;

colors = lines(2);

%% ========================================================================
% FIGURE 1: MANIPULATOR CONFIGURATION AND VELOCITY
% =========================================================================

state_plot = figure( ...
    'Color','w', ...
    'Name','LM State Trajectories');

tiledlayout(2,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');

%% Configuration

ax1 = nexttile;

hold on;

plot(t_plot,rad2deg(q_plot(1,:)), ...
    'Color',colors(1,:), ...
    'LineWidth',1.5);

plot(t_plot,rad2deg(q_plot(2,:)), ...
    'Color',colors(2,:), ...
    'LineWidth',1.5);

ylabel('$q$ (deg)', ...
    'Interpreter','latex', ...
    'FontSize',labelFont);

title('Manipulator Configuration');

legend('$q_1$','$q_2$', ...
    'Interpreter','latex', ...
    'FontSize',legendFont, ...
    'Location','best');

grid on;
box off;

%% Velocity

ax2 = nexttile;

hold on;

plot(t_plot,rad2deg(dq_plot(1,:)), ...
    'Color',colors(1,:), ...
    'LineWidth',1.5);

plot(t_plot,rad2deg(dq_plot(2,:)), ...
    'Color',colors(2,:), ...
    'LineWidth',1.5);

xlabel('Time (s)', ...
    'FontSize',labelFont);

ylabel('$\dot{q}$ (deg/s)', ...
    'Interpreter','latex', ...
    'FontSize',labelFont);

title('Manipulator Velocity');

legend('$\dot{q}_1$','$\dot{q}_2$', ...
    'Interpreter','latex', ...
    'FontSize',legendFont, ...
    'Location','best');

grid on;
box off;

linkaxes([ax1,ax2],'x');

set([ax1,ax2],'FontSize',axisFont);

%% ========================================================================
% FIGURE 2: TRANSFORMED CONTROL INPUTS
% =========================================================================

input_plot = figure( ...
    'Color','w', ...
    'Name','LM Transformed Control Inputs');

tiledlayout(2,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');

%% Generalized actuation

ax3 = nexttile;

hold on;

stairs(t_vec_sim,v_traj(1,:), ...
    'Color',colors(1,:), ...
    'LineWidth',1.5);

stairs(t_vec_sim,v_traj(2,:), ...
    'Color',colors(2,:), ...
    'LineWidth',1.5);

ylabel('$v$', ...
    'Interpreter','latex', ...
    'FontSize',labelFont);

title('Generalized Actuation');

legend('$v_1$','$v_2$', ...
    'Interpreter','latex', ...
    'FontSize',legendFont, ...
    'Location','best');

grid on;
box off;

%% Stiffness

ax4 = nexttile;

hold on;

stairs(t_vec_sim,z_traj(1,:), ...
    'Color',colors(1,:), ...
    'LineWidth',1.5);

stairs(t_vec_sim,z_traj(2,:), ...
    'Color',colors(2,:), ...
    'LineWidth',1.5);

xlabel('Time (s)', ...
    'FontSize',labelFont);

ylabel('$z$', ...
    'Interpreter','latex', ...
    'FontSize',labelFont);

title('Manipulator Stiffness');

legend('$z_1$','$z_2$', ...
    'Interpreter','latex', ...
    'FontSize',legendFont, ...
    'Location','best');

grid on;
box off;

linkaxes([ax3,ax4],'x');

set([ax3,ax4],'FontSize',axisFont);

%% ========================================================================
% FIGURE 3: CONFIGURATION VS INSTANTANEOUS EQUILIBRIUM
% =========================================================================

equilibrium_plot = figure( ...
    'Color','w', ...
    'Name','LM Equilibrium Configuration');

tiledlayout(2,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');

for limb = 1:2

    ax = nexttile;

    hold on;

    plot(t_plot,rad2deg(q_plot(limb,:)), ...
        'Color',colors(limb,:), ...
        'LineWidth',1.5);

    stairs(t_vec_sim, ...
        rad2deg(q_eq_traj(limb,:)), ...
        'k--', ...
        'LineWidth',1.3);

    ylabel(sprintf('$q_%d$ (deg)',limb), ...
        'Interpreter','latex', ...
        'FontSize',labelFont);

    title(sprintf('Limb %d Configuration',limb));

    legend('Simulated', ...
           'Instantaneous equilibrium', ...
           'Location','best', ...
           'FontSize',legendFont);

    grid on;
    box off;

    set(ax,'FontSize',axisFont);

    if limb == 2

        xlabel('Time (s)', ...
            'FontSize',labelFont);

    end

end

%% ========================================================================
% FIGURE 4: END-EFFECTOR TRAJECTORY
% =========================================================================

ee_plot = figure( ...
    'Color','w', ...
    'Name','LM End-Effector Trajectory');

hold on;

% Environmental geometry

h_env = plot( ...
    [V(:,1);V(1,1)], ...
    [V(:,2);V(1,2)], ...
    'k--', ...
    'LineWidth',1.2);

% End-effector trajectory

h_traj = plot( ...
    p_ee_plot(1,:), ...
    p_ee_plot(2,:), ...
    'b', ...
    'LineWidth',1.5);

% Initial position

h_start = scatter( ...
    p_ee_plot(1,1), ...
    p_ee_plot(2,1), ...
    50,'g','filled');

% Final position

h_end = scatter( ...
    p_ee_plot(1,end), ...
    p_ee_plot(2,end), ...
    50,'r','filled');

xlabel('$x$ (m)', ...
    'Interpreter','latex', ...
    'FontSize',labelFont);

ylabel('$y$ (m)', ...
    'Interpreter','latex', ...
    'FontSize',labelFont);

title('End-Effector Trajectory');

legend([h_env,h_traj,h_start,h_end], ...
    {'Environmental geometry', ...
     'End-effector trajectory', ...
     'Initial position', ...
     'Final position'}, ...
    'Location','best');

axis equal;
grid on;
box off;

set(gca,'FontSize',axisFont);

%% ========================================================================
% ROBOT ANIMATION
% =========================================================================

if generate_video

    % Existing plotting function.
    %
    % The function receives the complete configuration
    % trajectory and the corresponding integration step.

    Soft_CBF_plotting( ...
        q_traj, ...
        [c.l1,c.l2], ...
        H,h, ...
        c.F_max, ...
        c.k_env, ...
        dt);

end

%% ========================================================================
% STORE SIMULATION RESULTS
% =========================================================================

simulation_results = struct();

% Model and calibration

simulation_results.c = c;

simulation_results.calibration = calibration;

simulation_results.calibration_files = ...
    c.calibration_files;

% Simulation settings

simulation_results.control_mode = control_mode;

simulation_results.trajectory_type = trajectory_type;

simulation_results.dt = dt;

simulation_results.dt_control = dt_control;

% Time and state trajectories

simulation_results.time = t_vec_sim;

simulation_results.x = x_traj;

simulation_results.q = q_traj;

simulation_results.dq = dq_traj;

% Transformed control inputs

simulation_results.w_nom = w_nom_traj;

simulation_results.w = w_traj;

simulation_results.v = v_traj;

simulation_results.z = z_traj;

% Equilibrium configuration

simulation_results.q_eq = q_eq_traj;

% End-effector trajectory

simulation_results.p_ee = p_ee_traj;

% Environment

simulation_results.H = H;

simulation_results.h = h;

simulation_results.V = V;

%% ========================================================================
% RECONSTRUCT CHAMBER PRESSURES
% =========================================================================

% Pressure limits [hPa]
p_min = 0;
p_max = 200;

% Initialize pressure trajectory
p_traj = zeros(4,length(t_vec_sim));

for limb = 1:2

    % Chamber indices for current limb
    idx = (2*limb-1):(2*limb);

    if c.variable_stiffness(limb)

        %% Characterized limb: inverse input transformation

        B = c.convex{limb};

        for k = 1:length(t_vec_sim)

            v_i = v_traj(limb,k);
            z_i = z_traj(limb,k);

            % Reconstruct pressures using reference mapping
            p = B.map.L*[abs(v_i);
                         abs(v_i)/z_i];

            % Swap antagonistic chambers if the commanded
            % direction differs from the reference direction
            if sign(v_i) ~= B.map.sigma

                p = flipud(p);

            end

            p_traj(idx,k) = p;

        end

    else

        %% Uncharacterized limb: differential actuation

        p_traj(idx(1),:) = max( v_traj(limb,:),0);
        p_traj(idx(2),:) = max(-v_traj(limb,:),0);

    end

end

%% ========================================================================
% VERIFY CHAMBER PRESSURE LIMITS
% =========================================================================

pressure_tol = 1e-6;

if any(~isfinite(p_traj(:)))

    warning('Nonfinite reconstructed chamber pressures.');

end

if any(p_traj(:) < p_min-pressure_tol) || ...
   any(p_traj(:) > p_max+pressure_tol)

    warning('Reconstructed chamber pressures exceed limits.');

end

%% ========================================================================
% PLOT CHAMBER PRESSURE TRAJECTORIES
% =========================================================================

figure('Name','LM Chamber Pressure Trajectories', ...
       'Color','w');

tiledlayout(2,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');

%% Limb 1 chamber pressures

ax1 = nexttile;

hold on;

plot(t_vec_sim,p_traj(1,:), ...
    'LineWidth',1.5, ...
    'DisplayName','$p_1^+$');

plot(t_vec_sim,p_traj(2,:), ...
    'LineWidth',1.5, ...
    'DisplayName','$p_1^-$');

yline(p_max,'k--', ...
    'LineWidth',1.0, ...
    'HandleVisibility','off');

yline(p_min,'k--', ...
    'LineWidth',1.0, ...
    'HandleVisibility','off');

title('Limb 1 Chamber Pressures');

ylabel('$p$ (hPa)', ...
    'Interpreter','latex');

legend('Location','best', ...
       'Interpreter','latex');

grid on;

xlim([0 t_vec_sim(end)]);

ylim([min(-10,min(p_traj(1:2,:),[],'all')-10), ...
      max(210,max(p_traj(1:2,:),[],'all')+10)]);

%% Limb 2 chamber pressures

ax2 = nexttile;

hold on;

plot(t_vec_sim,p_traj(3,:), ...
    'LineWidth',1.5, ...
    'DisplayName','$p_2^+$');

plot(t_vec_sim,p_traj(4,:), ...
    'LineWidth',1.5, ...
    'DisplayName','$p_2^-$');

yline(p_max,'k--', ...
    'LineWidth',1.0, ...
    'HandleVisibility','off');

yline(p_min,'k--', ...
    'LineWidth',1.0, ...
    'HandleVisibility','off');

title('Limb 2 Chamber Pressures');

xlabel('Time (s)');

ylabel('$p$ (hPa)', ...
    'Interpreter','latex');

legend('Location','best', ...
       'Interpreter','latex');

grid on;

xlim([0 t_vec_sim(end)]);

ylim([min(-10,min(p_traj(3:4,:),[],'all')-10), ...
      max(210,max(p_traj(3:4,:),[],'all')+10)]);

%% Link time axes

linkaxes([ax1 ax2],'x');

%% ========================================================================
% OPTIONAL: SAVE SIMULATION RESULTS
% =========================================================================

% save('simulation_resultsLM.mat','simulation_results');

%% ========================================================================
% END
% =========================================================================
