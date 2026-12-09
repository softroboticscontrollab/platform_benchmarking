function w_nom = w_nominal_trajectoryLM_realizable(t,c)
% Feasible nominal transformed inputs [v1;v2;z1;z2].
% Requires c.convex (cell array from environment_feasibilityLM_results.mat),
% c.trajectory_type, c.variable_stiffness, c.z_constant.
% Optional c.z_step_duration (5 s), c.realizable_duration (20 s),
% c.realizable_num_steps (4), c.realizable_rho_max (0.95),
% c.realizable_p_max (200 hPa), c.realizable_q2_fixed (1 deg in radians).
% Uncalibrated limb 2 uses assumed v=p_plus-p_minus, fixed stiffness.
% No pressure or force guarantee is claimed for that limb's actual hardware.

%% ========================================================================
% LOAD CONVEX SUBSET AND TRAJECTORY PARAMETERS
% =========================================================================

assert(isscalar(t)&&isfinite(t)&&t>=0,'Invalid simulation time.');
assert(iscell(c.convex)&&numel(c.convex)>=2&&~isempty(c.convex{1}), ...
    'Load a successful limb 1 convex subset into c.convex.');
B = c.convex{1};
T = option(c,'realizable_duration',20);
Ts = option(c,'z_step_duration',5);
N = option(c,'realizable_num_steps',4);
rho_max = option(c,'realizable_rho_max',0.95);
P = option(c,'realizable_p_max',200);
q2fixed = option(c,'realizable_q2_fixed',deg2rad(1));
assert(T>0&&Ts>0&&N>=2&&N==floor(N)&&rho_max>=0&&rho_max<=1&&P>0, ...
    'Invalid realizable trajectory parameters.');
assert(q2fixed>0,'This task assumes positive near-straight limb 2.');
assert(numel(c.z_constant)==2&&numel(c.variable_stiffness)==2,'Expected two limbs.');
assert(abs(c.z_constant(1)-B.k0)<1e-6,'Limb 1 baseline differs from saved triangle.');
assert(B.q_contact>=B.q_min&&B.q_required<=B.q_max+1e-10, ...
    'Contact configuration outside triangle.');
assert(B.task_direction==1||B.task_direction==-1,'Invalid task direction.');
if isfield(B,'pressure_validation_passed')
    assert(B.pressure_validation_passed,'Limb 1 pressure validation failed.');
end

%% ========================================================================
% GENERATE NOMINAL TRAJECTORY FOR LIMB 1
% =========================================================================

% Default configuration of limb 2
q2 = q2fixed;
rho2 = 0;

% Initialize transformed inputs
v = zeros(2,1);
z = c.z_constant(:);

% Direction of environmental contact
sigma = option(c,'realizable_direction',B.task_direction);

assert(sigma == 1 || sigma == -1, ...
    'Invalid bending direction.');

% Normalized stiffness steps: 0 to rho_max
step_idx = min(floor(t/Ts),N-1);
rho = rho_max*step_idx/(N-1);

switch c.trajectory_type

    case 1

        %% Constant generalized actuation, variable stiffness

        r = B.k0*B.q_contact;
        v(1) = sigma*r;

        % Maximum stiffness at constant actuation
        z_max = min((B.d_t-r)/B.m_t, r/B.q_min);

        z(1) = schedule(B.k0,z_max,rho,c.variable_stiffness(1));

    case 2

        %% Constant equilibrium configuration, variable stiffness

        q1 = sigma*B.q_contact;

        [v(1),z(1)] = at_angle(B,q1,rho,c.variable_stiffness(1));

    case 3

        %% Continuous motion and stiffness modulation

        % First half: approach contact with limb 2 near straight
        approach = smoothstep(2*t/T);
        q1 = sigma*(B.q_min+(B.q_contact-B.q_min)*approach);

        % Continuous normalized stiffness schedule
        rho1 = rho_max*(0.5-0.5*cos(2*pi*min(t/T,1)));

        [v(1),z(1)] = at_angle(B,q1,rho1,c.variable_stiffness(1));

        % Second half: limb 2 increases environmental penetration
        push = smoothstep(2*t/T-1);

        if ~isempty(c.convex{2})

            B2 = c.convex{2};

            assert(B2.task_direction == 1, ...
                'Limb 2 reversal requires a separate transition strategy.');

            q2_target = B2.q_required;
            rho2 = rho1*push;

        else

            % Provisional target for uncharacterized limb 2
            q2_target = option(c,'realizable_q2_target',deg2rad(30));
            q2_target = min(q2_target,P/z(2));

        end

        assert(q2_target >= q2fixed, ...
            'Limb 2 target must exceed its initial angle.');

        q2 = q2fixed+(q2_target-q2fixed)*push;

    otherwise

        error('Invalid nominal trajectory type.');

end

%% ========================================================================
% GENERATE NOMINAL TRAJECTORY FOR LIMB 2
% =========================================================================

if ~isempty(c.convex{2})

    % Use the calibrated convex subset when available
    B2 = c.convex{2};

    assert(abs(c.z_constant(2)-B2.k0) < 1e-6, ...
        'Limb 2 baseline differs from saved triangle.');

    if isfield(B2,'pressure_validation_passed')
        assert(B2.pressure_validation_passed, ...
            'Limb 2 pressure validation failed.');
    end

    [v(2),z(2)] = at_angle(B2,q2,rho2,c.variable_stiffness(2));

else

    % Uncharacterized limb: constant stiffness and assumed actuation limit
    assert(~c.variable_stiffness(2), ...
        'Limb 2 variable stiffness requires a convex subset.');

    v(2) = z(2)*q2;

    assert(abs(v(2)) <= P+1e-8, ...
        'Provisional limb 2 actuation limit exceeded.');

end

%% ========================================================================
% VERIFY INPUT FEASIBILITY
% =========================================================================

for limb = 1:2

    if isempty(c.convex{limb})
        continue;
    end

    B_limb = c.convex{limb};

    if v(limb) > 0
        A = B_limb.A_pos;
    else
        A = B_limb.A_neg;
    end

    w_limb = [v(limb);z(limb)];

    assert(all(A*w_limb <= B_limb.d(:)+1e-7), ...
        'Nominal trajectory violates limb %d convex subset.',limb);

end

%% ========================================================================
% CONSTRUCT NOMINAL CONTROL INPUT
% =========================================================================

w_nom = [v(:);
         z(:)];

end

%% ========================================================================
% LOCAL FUNCTIONS
% =========================================================================

function [v,z] = at_angle(B,q,rho,variable)
% Generate feasible inputs at a prescribed equilibrium angle.

assert(abs(q) >= B.q_min-1e-10 && abs(q) <= B.q_max+1e-10, ...
    'Requested equilibrium angle outside saved triangle.');

z_max = B.d_t/(B.m_t+abs(q));
z = schedule(B.k0,z_max,rho,variable);
v = z*q;

end

function z = schedule(k,z_max,rho,variable)
% Interpolate between baseline and maximum feasible stiffness.

assert(z_max >= k-1e-8,'No feasible stiffness at requested input.');

if variable
    z = k+rho*(max(k,z_max)-k);
else
    z = k;
end

end

function y = smoothstep(x)
% Smooth transition from zero to one.

x = max(0,min(1,x));
y = x*x*(3-2*x);

end

function x = option(c,name,default)
% Read optional trajectory parameter or use its default.

if isfield(c,name)
    x = c.(name);
else
    x = default;
end

end
