function [M_inv, bolddotx, K, f, G] = dynamics_softLM(x, c, w)
% Two-limb PCC dynamics with variable stiffness through
% transformed control inputs v and z.
%
% Inputs:
%   x : 4x1 state [q1; q2; dq1; dq2]
%   c : model parameter structure
%   w : 4x1 transformed control input
%       [v1; v2; z1; z2]
%
% Outputs:
%   M_inv    : 2x2 inverse inertia matrix
%   bolddotx : 4x1 state derivative
%   K        : 2x2 stiffness matrix
%   f        : 4x1 control-affine drift vector
%   G        : 4x4 control-affine input matrix
%
% Required fields in c:
%   m2, m6, l1, l2, damping
%
% Model:
%   M(q)qdd + C(q,dq)dq + Ddq + K(z)q = v
%
% Control-affine representation:
%   dx = f(x) + G(x)*w
%
% Note:
%   Only the first limb has been experimentally
%   characterized for variable stiffness.
%
%   Until the second limb is characterized, enforce
%   z2 = c.k2 outside this dynamics function.

    %% States

    q = x(1:2);
    q_dot = x(3:4);

    %% Transformed control inputs

    v = w(1:2);
    z = w(3:4);

    %% PCC dynamics matrices

    M = get_M_compLM( ...
        q(1), q(2), c.l1, c.l2, c.m2, c.m6);

    C = get_C_compLM( ...
        q(1), q(2), q_dot(1), q_dot(2), ...
        c.l1, c.l2, c.m6);

    %% Damping matrix

    D = diag(c.damping*ones(1,2));

    %% Stiffness matrix

    K = diag(z);

    %% Inverse inertia matrix

    M_inv = M \ eye(2);

    %% Control-affine drift vector

    f = [q_dot;
         -M_inv*(C*q_dot + D*q_dot)];

    %% Control-affine input matrix

    G = [zeros(2,2), zeros(2,2);
         M_inv,     -M_inv*diag(q)];

    %% State derivative

    bolddotx = f + G*w;

end