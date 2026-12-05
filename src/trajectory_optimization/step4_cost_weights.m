function [out1, info] = step4_cost_weights(x, M, P, eval_fn)
%STEP4_COST_WEIGHTS  Centralized weights and phase-aware flatness cost.

%% 1. Centralized Weight Definitions
W.w_aT       = 0.5;        % thrust effort weight
W.w_omega    = 3.0;        % body angular rate smoothness weight
W.rho_vert   = 25.0;       % [1/s] brisk vertical climb/descent into transition
W.rho_fly    = 90.0;       % [1/s] strong time weight -> ~5 m/s cruise & curved transition

% Soft constraint penalties
W.pen_v_vert = 4000;       % vertical climb/descent speed > v_vert_max
W.pen_v      = 4000;       % transition & cruise speed > v_max
W.pen_aT     = 1500;       % aT outside [aT_min, aT_max]
W.pen_omega  = 2500;       % ||omega|| > w_max
W.pen_sing   = 5e4;        % ||a - g|| < eps_ss
W.pen_ground = 6000;       % z > z_ground

if nargin == 0
    out1 = W;
    info = struct();
    return;
end

%% 2. Evaluate Coupled MINCO Trajectory & Flatness Transform
try
    Y = eval_fn(x);
    S = step2_flatness(Y.p, Y.v, Y.a, Y.j, P, Y.time);
catch err
    out1 = 1e9;
    info = struct('error', err.message);
    return;
end

dt = Y.dt(:);
aT = S.aT;
wn = sqrt(sum(S.omega.^2, 2));
vn = sqrt(sum(Y.v.^2, 2));
G  = sqrt(sum((Y.a - repmat(P.g_vec.', size(Y.a, 1), 1)).^2, 2));

is_vert = (Y.phase == 1) | (Y.phase == 5);
is_fly  = ~is_vert;

%% 3. Objective Cost (Control Effort + Phase-Weighted Flight Time)
T_vert = sum(dt(is_vert));
T_fly  = sum(dt(is_fly));

J_effort = W.w_aT     * sum((aT.^2) .* dt) ...
         + W.w_omega  * sum((wn.^2) .* dt) ...
         + W.rho_vert * T_vert ...
         + W.rho_fly  * T_fly;

%% 4. Soft Constraint Penalties
pen_vv = W.pen_v_vert * sum((max(vn(is_vert) - P.lim.v_vert_max, 0).^2) .* dt(is_vert));
pen_vf = W.pen_v      * sum((max(vn(is_fly)  - P.lim.v_max, 0).^2)      .* dt(is_fly));
pen_aT = W.pen_aT     * sum((max(aT - P.lim.aT_max, 0).^2 + ...
                             max(P.lim.aT_min - aT, 0).^2) .* dt);
pen_w  = W.pen_omega  * sum((max(wn - P.lim.w_max, 0).^2) .* dt);
pen_s  = W.pen_sing   * sum((max(P.lim.eps_ss - G, 0).^2) .* dt);
pen_g  = W.pen_ground * sum((max(Y.p(:, 3) - P.lim.z_ground, 0).^2) .* dt);

J_pen = pen_vv + pen_vf + pen_aT + pen_w + pen_s + pen_g;
J     = J_effort + J_pen;

if ~isfinite(J), J = 1e9; end
out1 = J;

if nargout > 1
    info = struct('J', J, 'J_effort', J_effort, 'J_pen', J_pen, ...
                  'v_vert_max', max([0; vn(is_vert)]), ...
                  'v_fly_max',  max([0; vn(is_fly)]), ...
                  'w_max', max(wn), 'aT_min', min(aT), 'aT_max', max(aT));
end
end