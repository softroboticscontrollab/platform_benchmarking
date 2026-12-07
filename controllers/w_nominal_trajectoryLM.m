function w_nom = w_nominal_trajectoryLM(t,c)
% w_nominal_trajectoryLM
%
% Generate prescribed generalized actuation and
% stiffness trajectories for the two-limb PCC model.
%
% Inputs:
%   t : current simulation time [s]
%   c : model and trajectory parameter structure
%
% Output:
%   w_nom : 4x1 nominal transformed control input
%
%           [v1;
%            v2;
%            z1;
%            z2]
%
% Trajectory types:
%
%   1: Constant actuation, variable stiffness
%   2: Constant equilibrium pose, variable stiffness
%   3: Continuous actuation and stiffness trajectories

%% ========================================================================
% GENERATE STIFFNESS TRAJECTORY
% =========================================================================

switch c.trajectory_type

    case {1,2}

        %% Stepwise stiffness trajectory

        num_steps = size(c.z_step_values,2);

        step_idx = floor(t/c.z_step_duration)+1;

        step_idx = max(1,min(step_idx,num_steps));

        z = c.z_step_values(:,step_idx);

    case 3

        %% Continuous stiffness trajectory

        omega_z = 2*pi./c.z_period;

        z = c.z_nominal + ...
            c.z_amplitude.*sin( ...
            omega_z*t+c.z_phase);

    otherwise

        error('Invalid nominal trajectory type.');

end

%% ========================================================================
% ENFORCE CONSTANT STIFFNESS
% =========================================================================

% Override the prescribed stiffness for limbs
% that have not been characterized.

for limb = 1:2

    if ~c.variable_stiffness(limb)

        z(limb) = c.z_constant(limb);

    end

end

%% ========================================================================
% GENERATE GENERALIZED ACTUATION
% =========================================================================

switch c.trajectory_type

    case 1

        %% Constant generalized actuation

        v = c.v_constant;

    case 2

        %% Constant equilibrium configuration
        %
        % K(z)*q_eq = v
        %
        % v = diag(z)*q_eq_des

        v = z.*c.q_eq_des;

    case 3

        %% Continuous generalized actuation

        omega_v = 2*pi./c.v_period;

        v = c.v_offset + ...
            c.v_amplitude.*sin( ...
            omega_v*t+c.v_phase);

end

%% ========================================================================
% CONSTRUCT NOMINAL CONTROL INPUT
% =========================================================================

w_nom = [v(:);
         z(:)];

end