function [M_inv, bolddotx, K] = dynamics_softQM(x, c, u)
% dynamics_softQM
% Two-limb PCC dynamics with quadratic-mapping-based
% stiffness for the first limb.
%
% Inputs:
%   x : 4x1 state [q1; q2; dq1; dq2]
%   c : model parameter structure
%   u : 4x1 chamber pressures [p1+; p1-; p2+; p2-]
%
% Outputs:
%   M_inv    : 2x2 inverse inertia matrix
%   bolddotx : 4x1 state derivative
%   K        : 2x2 stiffness matrix
%
% Required fields in c:
%   m2, m6, l1, l2, damping, k2
%   alpha : 2x4 pressure-to-torque matrix
%   beta  : 6x1 quadratic equilibrium coefficients
%
% Model:
%   M(q)qdd + C(q,dq)dq + Ddq + K(u)q = alpha*u

    %% States
    q = x(1:2);
    q_dot = x(3:4);

    %% PCC dynamics matrices
    M = get_M_comp( ...
        q(1), q(2), c.l1, c.l2, c.m2, c.m6);

    C = get_C_comp( ...
        q(1), q(2), q_dot(1), q_dot(2), ...
        c.l1, c.l2, c.m6);

    %% Damping
    D = diag(c.damping*ones(1,2));

    %% Pressure inputs for first limb
    p1 = u(1);
    p2 = u(2);

    %% Quadratic equilibrium mapping
    phi = [1;
           p1;
           p2;
           p1^2;
           p1*p2;
           p2^2];

    q_eq1 = c.beta(:).' * phi;

    %% Actuator generalized torque
    tau = c.alpha * u;

    %% Pressure-dependent stiffness: first limb
    % Avoid evaluating the ratio at a zero equilibrium angle.
    if abs(q_eq1) < 1e-8
        error(['Quadratic stiffness undefined: ', ...
               'q_eq1 is approximately zero.']);
    end

    k1_QM = tau(1) / q_eq1;

    if ~isfinite(k1_QM) || k1_QM <= 0
        error(['Invalid inferred stiffness: ', ...
               'k1_QM = %.6f'], k1_QM);
    end

    %% Stiffness matrix
    % First limb: quadratic mapping
    % Second limb: original constant stiffness
    K = diag([k1_QM, c.k2]);

    %% Coupled dynamics
    q_ddot = M \ ( ...
        tau ...
        - C*q_dot ...
        - D*q_dot ...
        - K*q);

    %% Outputs
    M_inv = inv(M);
    bolddotx = [q_dot; q_ddot];

end
