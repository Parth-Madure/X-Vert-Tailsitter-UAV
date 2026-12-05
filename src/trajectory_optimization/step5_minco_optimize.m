function RP = step5_minco_optimize(kind, opt)
%STEP5_MINCO_OPTIMIZE  Single globally C3 MINCO spline with curved transitions,
%                      fast SQP time optimization, audit, and export.
%
%   RP = step5_minco_optimize('circle')
%   RP = step5_minco_optimize('lemniscate')

if nargin < 1 || isempty(kind), kind = 'circle'; end
if nargin < 2 || isempty(opt),  opt  = struct(); end

%% 1. Load Parameters, Waypoints, and Weights
P = step1_params();
M = step3_waypoints(kind, opt);
W = step4_cost_weights();

fprintf('=== MINCO Tailsitter Pipeline (%s | v_vert <= %.1f | v_cruise <= %.1f m/s) ===\n', ...
        M.meta.kind, P.lim.v_vert_max, P.lim.v_max);
fprintf('Waypoints: %d | Segments: %d | Path length: %.1f m\n', ...
        M.meta.nwp, numel(M.L_seg), M.meta.path_len);

%% 2. Precompute Constant MINCO Basis Matrices
cache = build_minco_cache(P.opt.K_seg);

%% 3. Smooth Phase-Time Decision Vector
if M.has_vertical
    L1 = sum(M.L_seg(M.seg_phase == 1));
    L2 = sum(M.L_seg(M.seg_phase == 2));
    L3 = sum(M.L_seg(M.seg_phase == 3));
    L4 = sum(M.L_seg(M.seg_phase == 4));
    L5 = sum(M.L_seg(M.seg_phase == 5));

    v_tr0 = 0.5 * (M.meta.v_vert + M.meta.v_cruise);
    T1_0  = max(L1 / M.meta.v_vert * 1.35, 1.2);
    T2_0  = L2 / v_tr0;
    T3_0  = L3 / M.meta.v_cruise;
    T4_0  = L4 / v_tr0;
    T5_0  = max(L5 / M.meta.v_vert * 1.35, 1.2);

    % x = [T_climb, T_tr_up, T_cruise, T_tr_dn, T_desc, eta_curv]
    x0 = [T1_0,            T2_0,            T3_0,              T4_0,            T5_0,            0.25];
    lb = [L1/P.lim.v_vert_max, L2/P.lim.v_max, L3/P.lim.v_max, L4/P.lim.v_max, L5/P.lim.v_vert_max, 0.00];
    ub = [4.0*T1_0,        3.0*T2_0,        2.5*T3_0,          3.0*T4_0,        4.0*T5_0,        2.00];
else
    L_all = sum(M.L_seg);
    T_0   = L_all / M.meta.v_cruise * 1.15;
    x0    = [T_0,               2.0, 0.25];
    lb    = [L_all/P.lim.v_max, 1.1, 0.00];
    ub    = [3.0*T_0,           4.5, 2.00];
end

%% 4. Optimize Smooth Time Parameters via Fast SQP
eval_fn = @(x_) eval_coupled_quad(x_, M, cache);
cost_fn = @(x_) step4_cost_weights(x_, M, P, eval_fn);

t_tic = tic;
if P.opt.use_fmincon && exist('fmincon', 'file') == 2
    fopt = optimoptions('fmincon', ...
        'Algorithm',              'sqp', ...
        'Display',                'iter', ...
        'MaxFunctionEvaluations', P.opt.maxFev, ...
        'MaxIterations',          P.opt.maxIter, ...
        'StepTolerance',          P.opt.TolX, ...
        'OptimalityTolerance',    P.opt.TolFun, ...
        'FiniteDifferenceType',   'forward', ...
        'TypicalX',               x0);
    [xopt, Jopt, exitflag, solver_out] = fmincon(cost_fn, x0, [],[],[],[], lb, ub, [], fopt);
else
    [xopt, Jopt, exitflag, solver_out] = pattern_search_fallback(cost_fn, x0, lb, ub, P.opt);
end
fprintf('Optimization finished in %.2f s | exitflag = %d | J = %.2f\n', ...
        toc(t_tic), exitflag, Jopt);

%% 5. Snap Total Duration to Exact 100 Hz Grid & Evaluate Final Trajectory
T_opt = unpack_segment_times(xopt, M);
Tf    = sum(T_opt);
K     = max(1, round(Tf * P.fs));
T_opt = T_opt * ((K / P.fs) / Tf);

traj = minco_solve_fast(M.Q, T_opt, M.bc, cache);
Y    = minco_sample_uniform(traj, M.seg_phase, P.fs, cache);
S    = step2_flatness(Y.p, Y.v, Y.a, Y.j, P, P.fs);

%% 6. Feasibility & Consistency Audit
A = audit_trajectory(Y, S, P);

%% 7. Assemble Result & Export via Step 6
RP          = struct();
RP.time     = Y.time;
RP.phase    = Y.phase;
RP.p        = Y.p;       RP.v      = Y.v;
RP.a        = Y.a;       RP.j      = Y.j;
RP.R        = S.R;       RP.q      = S.q;
RP.omega    = S.omega;   RP.aT     = S.aT;
RP.aTdot    = S.aTdot;   RP.alpha  = S.alpha;
RP.psi      = S.psi;     RP.psidot = S.psidot;
RP.Q        = M.Q;       RP.T      = T_opt;
RP.xopt     = xopt;      RP.traj   = traj;
RP.meta     = M.meta;    RP.audit  = A;
RP.params   = P;         RP.weights= W;
RP.cost     = Jopt;      RP.exitflag = exitflag;
RP.solver   = solver_out;

RP = step6_plot_and_export(RP, P, opt);
end

%% =====================================================================
%% Smooth Phase-to-Segment Time Mapping & Fast MINCO Solvers
%% =====================================================================
function T = unpack_segment_times(x, M)
L  = M.L_seg;
ph = M.seg_phase;
T  = zeros(size(L));

if M.has_vertical
    T_cl     = x(1);
    T_tr_up  = x(2);
    T_cr     = x(3);
    T_tr_dn  = x(4);
    T_dn     = x(5);
    eta_curv = x(6);

    idx1 = (ph == 1);  idx2 = (ph == 2);  idx3 = (ph == 3);
    idx4 = (ph == 4);  idx5 = (ph == 5);

    % 1. Vertical climb (gentle rest-release ramp on first segment)
    w1 = L(idx1);  w1(1) = w1(1) * 1.45;
    T(idx1) = T_cl * (w1 / sum(w1));

    % 3. Level cruise (curvature-adaptive smooth pacing)
    w3 = L(idx3) .* (1 + eta_curv * M.kappa_norm(idx3));
    T(idx3) = T_cr * (w3 / sum(w3));

    % 5. Vertical descent (gentle rest-arrival ramp on final segment)
    w5 = L(idx5);  w5(end) = w5(end) * 1.45;
    T(idx5) = T_dn * (w5 / sum(w5));

    % 2 & 4. Curved transitions: smoothly ramp segment speed between vertical & cruise
    v1 = sum(L(idx1)) / max(T_cl, 0.1);
    v3 = sum(L(idx3)) / max(T_cr, 0.1);
    v5 = sum(L(idx5)) / max(T_dn, 0.1);

    s_up = linspace(0.15, 0.85, sum(idx2));
    v_up = v1 + (v3 - v1) * s_up;
    w2   = L(idx2) ./ max(v_up, 0.5);
    T(idx2) = T_tr_up * (w2 / sum(w2));

    s_dn = linspace(0.15, 0.85, sum(idx4));
    v_dn = v3 + (v5 - v3) * s_dn;
    w4   = L(idx4) ./ max(v_dn, 0.5);
    T(idx4) = T_tr_dn * (w4 / sum(w4));
else
    T_tot    = x(1);
    eta_end  = x(2);
    eta_curv = x(3);
    w = L .* (1 + eta_curv * M.kappa_norm);
    w(1) = w(1) * eta_end;  w(end) = w(end) * eta_end;
    T = T_tot * (w / sum(w));
end
end

function Y = eval_coupled_quad(x, M, cache)
T    = unpack_segment_times(x, M);
traj = minco_solve_fast(M.Q, T, M.bc, cache);
Y    = minco_sample_seg(traj, M.seg_phase, cache);
end

function cache = build_minco_cache(K_seg)
A = zeros(8, 8);
for k = 0:7
    A(2, k+1) = 1;
    A(4, k+1) = k;
    A(6, k+1) = k*(k-1);
    A(8, k+1) = k*(k-1)*(k-2);
end
A(1,1) = 1; A(3,2) = 1; A(5,3) = 2; A(7,4) = 6;
Ainv = A \ eye(8);

W  = zeros(8, 8);
d4 = zeros(8, 1);
for k = 4:7, d4(k+1) = k*(k-1)*(k-2)*(k-3); end
for i = 5:8
    for j = 5:8
        W(i, j) = d4(i) * d4(j) / ((i-5) + (j-5) + 1);
    end
end
G8 = Ainv.' * W * Ainv;

B = cell(4, 1);
for ord = 0:3
    Dm = zeros(8, 8);
    for k = ord:7
        if ord == 0, c = 1; else, c = prod((k - ord + 1):k); end
        Dm(k+1, k-ord+1) = c;
    end
    B{ord+1} = Dm;
end

u_seg = (1:K_seg).' / K_seg;
Vp    = ones(8, K_seg);
for k = 1:7, Vp(k+1, :) = Vp(k, :) .* u_seg.'; end
DV = cell(4, 1);
for ord = 0:3, DV{ord+1} = B{ord+1} * Vp; end

cache = struct('Ainv', Ainv, 'G8', G8, ...
               'G_LL', G8([3 5 7], [3 5 7]), ...
               'G_RR', G8([4 6 8], [4 6 8]), ...
               'G_LR', G8([3 5 7], [4 6 8]), ...
               'G_L',  G8([3 5 7], :), ...
               'G_R',  G8([4 6 8], :), ...
               'B', {B}, 'DV', {DV}, 'u_seg', u_seg, 'K_seg', K_seg);
end

function traj = minco_solve_fast(Q, T, bc, cache)
T  = T(:).';
M  = size(Q, 2) - 1;
nX = 3 * (M - 1);

V = zeros(3, M+1); Acc = zeros(3, M+1); Jrk = zeros(3, M+1);
V(:,1)   = bc.v0(:);  Acc(:,1)   = bc.a0(:);  Jrk(:,1)   = bc.j0(:);
V(:,M+1) = bc.vf(:);  Acc(:,M+1) = bc.af(:);  Jrk(:,M+1) = bc.jf(:);

if M > 1
    H     = zeros(nX);
    g_all = zeros(nX, 3);
    for m = 1:M
        Tm   = T(m);
        inv7 = 1 / Tm^7;
        dT   = [Tm; Tm^2; Tm^3];
        D    = dT * dT.';

        b0       = zeros(8, 3);
        b0(1, :) = Q(:, m).';
        b0(2, :) = Q(:, m+1).';
        if m == 1
            b0(3,:) = Tm*bc.v0.'; b0(5,:) = Tm^2*bc.a0.'; b0(7,:) = Tm^3*bc.j0.';
        end
        if m == M
            b0(4,:) = Tm*bc.vf.'; b0(6,:) = Tm^2*bc.af.'; b0(8,:) = Tm^3*bc.jf.';
        end

        if m > 1
            idxL = 3*(m-2) + (1:3);
            H(idxL, idxL) = H(idxL, idxL) + inv7 * (D .* cache.G_LL);
            g_all(idxL,:) = g_all(idxL,:) + inv7 * (dT .* (cache.G_L * b0));
        end
        if m < M
            idxR = 3*(m-1) + (1:3);
            H(idxR, idxR) = H(idxR, idxR) + inv7 * (D .* cache.G_RR);
            g_all(idxR,:) = g_all(idxR,:) + inv7 * (dT .* (cache.G_R * b0));
        end
        if m > 1 && m < M
            H_LR = inv7 * (D .* cache.G_LR);
            H(idxL, idxR) = H(idxL, idxR) + H_LR;
            H(idxR, idxL) = H(idxR, idxL) + H_LR.';
        end
    end
    Xsol = (-H \ g_all).';
    for m = 2:M
        idx = 3*(m-2) + 1;
        V(:, m)   = Xsol(:, idx);
        Acc(:, m) = Xsol(:, idx+1);
        Jrk(:, m) = Xsol(:, idx+2);
    end
end

C = zeros(3, M, 8);
for m = 1:M
    Tm  = T(m);
    B_m = [Q(:,m).'; Q(:,m+1).'; Tm*V(:,m).'; Tm*V(:,m+1).'; ...
           Tm^2*Acc(:,m).'; Tm^2*Acc(:,m+1).'; Tm^3*Jrk(:,m).'; Tm^3*Jrk(:,m+1).'];
    C(:, m, :) = (cache.Ainv * B_m).';
end
traj = struct('Q', Q, 'T', T, 'M', M, 'V', V, 'A', Acc, 'J', Jrk, 'C', C, 'bc', bc);
end

function Y = minco_sample_seg(traj, seg_phase, cache)
M  = traj.M;
Ks = cache.K_seg;
N  = M * Ks + 1;

Y.time  = zeros(N, 1);
Y.dt    = zeros(N, 1);
Y.phase = zeros(N, 1);
Y.p     = zeros(N, 3);
Y.v     = zeros(N, 3);
Y.a     = zeros(N, 3);
Y.j     = zeros(N, 3);

Y.p(1,:)   = traj.Q(:,1).';
Y.v(1,:)   = traj.bc.v0.';
Y.a(1,:)   = traj.bc.a0.';
Y.j(1,:)   = traj.bc.j0.';
Y.dt(1)    = traj.T(1) / (2 * Ks);
Y.phase(1) = seg_phase(1);

t0  = 0;
row = 1;
for m = 1:M
    Tm  = traj.T(m);
    Cm  = reshape(traj.C(:, m, :), 3, 8);
    idx = row + (1:Ks);

    Y.time(idx)  = t0 + cache.u_seg * Tm;
    Y.dt(idx)    = Tm / Ks;
    Y.phase(idx) = seg_phase(m);
    Y.p(idx, :)  = (Cm * cache.DV{1}).';
    Y.v(idx, :)  = (Cm * cache.DV{2}).' / Tm;
    Y.a(idx, :)  = (Cm * cache.DV{3}).' / (Tm^2);
    Y.j(idx, :)  = (Cm * cache.DV{4}).' / (Tm^3);

    t0  = t0 + Tm;
    row = row + Ks;
end
Y.Tf = t0;
end

function Y = minco_sample_uniform(traj, seg_phase, fs, cache)
Tf    = sum(traj.T);
K     = max(1, round(Tf * fs));
t     = (0:K).' / fs;
N     = numel(t);
edges = [0, cumsum(traj.T)];

Y = struct('time', t, 'Tf', Tf, 'phase', zeros(N, 1), ...
           'p', zeros(N,3), 'v', zeros(N,3), 'a', zeros(N,3), 'j', zeros(N,3));

for m = 1:traj.M
    if m < traj.M
        sel = find(t >= edges(m) - 1e-12 & t < edges(m+1) - 1e-12);
    else
        sel = find(t >= edges(m) - 1e-12 & t <= edges(m+1) + 1e-12);
    end
    if isempty(sel), continue; end
    Tm = traj.T(m);
    u  = min(max((t(sel) - edges(m)) / Tm, 0), 1);
    Vp = ones(8, numel(u));
    for k = 1:7, Vp(k+1, :) = Vp(k, :) .* u.'; end
    Cm = reshape(traj.C(:, m, :), 3, 8);

    Y.phase(sel) = seg_phase(m);
    Y.p(sel, :)  = (Cm * cache.B{1} * Vp).';
    Y.v(sel, :)  = (Cm * cache.B{2} * Vp).' / Tm;
    Y.a(sel, :)  = (Cm * cache.B{3} * Vp).' / (Tm^2);
    Y.j(sel, :)  = (Cm * cache.B{4} * Vp).' / (Tm^3);
end
end

function A = audit_trajectory(Y, S, P)
N  = size(Y.p, 1);
vn = sqrt(sum(Y.v.^2, 2));
wn = sqrt(sum(S.omega.^2, 2));
G  = sqrt(sum((Y.a - repmat(P.g_vec.', N, 1)).^2, 2));

is_vert   = (Y.phase == 1) | (Y.phase == 5);
is_cruise = (Y.phase == 3);
is_fly    = ~is_vert;

dang = zeros(N-1, 1);
for k = 2:N
    c = (trace(S.R(:,:,k).' * S.R(:,:,k-1)) - 1) / 2;
    dang(k-1) = rad2deg(acos(min(max(c, -1), 1)));
end
dpsi = rad2deg(max(abs(atan2(sin(diff(S.psi)), cos(diff(S.psi))))));

A.N            = N;
A.Tf           = Y.time(end);
A.dt           = mean(diff(Y.time));
A.path_len     = sum(sqrt(sum(diff(Y.p, 1, 1).^2, 2)));
A.altitude     = max(-Y.p(:, 3));
A.v_vert_max   = max([0; vn(is_vert)]);
A.v_fly_max    = max([0; vn(is_fly)]);
A.v_cruise_avg = mean(vn(is_cruise));
A.v_max        = max(vn);
A.aT_min       = min(S.aT);
A.aT_max       = max(S.aT);
A.w_max        = max(wn);
A.G_min        = min(G);
A.dangle_max   = max(dang);
A.dpsi_max     = dpsi;
A.z_max        = max(Y.p(:, 3));
A.recon_err    = S.recon_err;
A.coord_err    = S.coord_err;

checks = { ...
    'Flatness dynamic consistency (< 1e-6)',  A.recon_err < 1e-6; ...
    'Coordinated flight sideslip (< 1e-6)',   A.coord_err < 1e-6; ...
    'All signals finite',                     all(isfinite([Y.p(:); Y.v(:); Y.a(:); S.aT(:); S.omega(:)])); ...
    'Vertical speed <= v_vert_max',           A.v_vert_max <= P.lim.v_vert_max + 0.05; ...
    'Transition/Cruise speed <= v_max',       A.v_fly_max <= P.lim.v_max + 0.05; ...
    'Thrust accel in [aT_min, aT_max]',       A.aT_min >= P.lim.aT_min - 0.05 && A.aT_max <= P.lim.aT_max + 0.05; ...
    'Body rate <= w_max',                     A.w_max <= P.lim.w_max + 0.05; ...
    'Singularity guard ||a-g|| >= eps_ss',    A.G_min >= P.lim.eps_ss; ...
    'Attitude continuous (< 5 deg/step)',     A.dangle_max < 5; ...
    'Heading continuous (< 5 deg/step)',      A.dpsi_max < 5; ...
    'Above ground plane (z <= z_ground)',     A.z_max <= P.lim.z_ground};

A.checks = checks;
A.n_fail = sum(~cell2mat(checks(:, 2)));
A.ok     = (A.n_fail == 0);

fprintf('\n================ PLAN AUDIT ================\n');
fprintf('Samples: %d @ %.0f Hz (Tf = %.2f s) | Path: %.1f m | Alt: %.2f m\n', ...
        A.N, 1/A.dt, A.Tf, A.path_len, A.altitude);
fprintf('Climb/Desc max |v|: %.2f m/s | Cruise |v|: max %.2f (mean %.2f) m/s\n', ...
        A.v_vert_max, A.v_fly_max, A.v_cruise_avg);
fprintf('aT: [%.2f, %.2f] m/s^2 | Max |w|: %.1f deg/s | Max dR: %.2f deg\n', ...
        A.aT_min, A.aT_max, rad2deg(A.w_max), A.dangle_max);
fprintf('Flatness err: %.2e m/s^2 | Coord err: %.2e\n', A.recon_err, A.coord_err);
fprintf('--------------------------------------------\n');
for k = 1:size(checks, 1)
    tag = 'PASS'; if ~checks{k, 2}, tag = 'FAIL'; end
    fprintf('  [%s] %s\n', tag, checks{k, 1});
end
fprintf('============================================\n\n');
end

function [x, fval, exitflag, out] = pattern_search_fallback(fun, x0, lb, ub, opt)
x = min(max(x0(:).', lb(:).'), ub(:).');
f = fun(x); nfev = 1; iters = 0; exitflag = 0;
step = 0.25 * max(abs(x), 0.5);
while iters < opt.maxIter && nfev < opt.maxFev && max(step) > 1e-3
    iters = iters + 1; improved = false;
    for i = 1:numel(x)
        for s = [1, -1]
            xt = x; xt(i) = min(max(x(i) + s*step(i), lb(i)), ub(i));
            if xt(i) == x(i), continue; end
            ft = fun(xt); nfev = nfev + 1;
            if ft < f - 1e-10*abs(f)
                x = xt; f = ft; improved = true; break;
            end
            if nfev >= opt.maxFev, break; end
        end
        if nfev >= opt.maxFev, break; end
    end
    if ~improved, step = 0.5 * step; end
end
fval = f;
if max(step) <= 1e-3, exitflag = 1; end
out = struct('iterations', iters, 'funcCount', nfev);
end