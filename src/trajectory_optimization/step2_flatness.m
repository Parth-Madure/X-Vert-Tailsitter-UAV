function S = step2_flatness(p, v, a, j, P, t_or_fs)
%STEP2_FLATNESS  Differential-flatness transform with branch-locked airfoil aero.
%
%   S = step2_flatness(p, v, a, j, P, t_or_fs)
%   t_or_fs : scalar sampling frequency [Hz] OR N x 1 time vector.

if nargin < 6 || isempty(t_or_fs)
    t_or_fs = P.fs;
end

N = size(p, 1);
if isscalar(t_or_fs)
    t_vec = (0:N-1).' / t_or_fs;
else
    t_vec = t_or_fs(:);
end

att_dep = strcmpi(P.aero.mode, 'airfoil');
g = P.g_vec(:);
w = P.wind(:);

S = struct();
S.aT      = zeros(N, 1);
S.aTdot   = zeros(N, 1);
S.omega   = zeros(N, 3);
S.alpha   = zeros(N, 1);
S.gamma   = zeros(N, 1);
S.R       = zeros(3, 3, N);
S.q       = zeros(N, 4);
S.vB      = zeros(N, 3);
S.hold    = false(N, 1);
S.rate_fd = false(N, 1);

% Align initial body heading with first non-zero horizontal velocity
hdg0 = 0;
for k = 1:N
    va_k = v(k, :).' - w;
    if norm(va_k(1:2)) > 1e-3
        hdg0 = atan2(va_k(2), va_k(1));
        break;
    end
end
R_prev       = [cos(hdg0) -sin(hdg0) 0; sin(hdg0) cos(hdg0) 0; 0 0 1] * ...
               [0 0 1; 0 1 0; -1 0 0];
alpha_prev   = 0;
gamma_prev   = 0;
prev_yb_free = true;

a_rec = zeros(N, 3);
coord = zeros(N, 1);

for k = 1:N
    va = v(k, :).' - w;
    f  = a(k, :).' - g;
    V  = norm(va);
    G  = norm(f);

    if G < P.lim.eps_ss
        Rk        = R_prev;
        aa_hold   = aero_accel(Rk.' * va, P);
        aT        = f.' * Rk(:, 1) - aa_hold(1);
        aTdot     = 0;
        omega     = zeros(3, 1);
        alpha     = alpha_prev;
        gamma     = gamma_prev;
        S.hold(k) = true;
        yb_free   = true;
    else
        c_y     = cross(va, f);
        yb_free = (V < 1e-4) || (norm(c_y) <= 1e-9 * V * G);

        if ~yb_free
            yb = c_y / norm(c_y);
            if yb.' * R_prev(:, 2) < 0
                yb = -yb;
            end
            gamma = sign_dot(c_y, R_prev(:, 2)) * atan2(norm(c_y), f.' * va);
        else
            yb    = R_prev(:, 2);
            gamma = gamma_prev;
        end

        if att_dep
            if yb_free
                xb = f / G;
                yb = yb - xb * (xb.' * yb);
                yb = yb / max(norm(yb), 1e-9);
                Rk = [xb, yb, cross(xb, yb)];
                vB = Rk.' * va;
                aa = aero_accel(vB, P);
                aT = f.' * xb - aa(1);
                alpha = atan2(vB(3), vB(1));
            else
                if prev_yb_free || V < 0.3
                    al_init = gamma;
                else
                    al_init = alpha_prev;
                end
                alpha = solve_alpha(V*V, G, gamma, al_init, P);
                xb    = rot_exp(alpha, yb) * (va / V);
                vB_t  = V * [cos(alpha); 0; sin(alpha)];
                aa_t  = aero_accel(vB_t, P);
                aT    = G * cos(gamma - alpha) - aa_t(1);
                Rk    = orthonormalize_triad(xb, yb, R_prev);
                vB    = Rk.' * va;
            end
        else
            fa = aero_accel_inertial(va, yb, P, ~yb_free);
            fT = f - fa;
            aT = norm(fT);
            if aT < 1e-9, xb = R_prev(:, 1); else, xb = fT / aT; end
            Rk    = orthonormalize_triad(xb, yb, R_prev);
            vB    = Rk.' * va;
            alpha = atan2(vB(3), vB(1));
        end

        % Body angular velocity and thrust jerk
        rate_ok = (~yb_free) && (V > P.lim.v_min) && (G > P.lim.eps_ss) && ...
                  (abs(gamma) > P.lim.gamma_min) && (aT > 1e-9);
        if rate_ok
            [omega, aTdot, ok_lin] = rate_from_flat(Rk, a(k,:).', j(k,:).', vB, aT, P);
            rate_ok = ok_lin && all(isfinite(omega));
        end

        if ~rate_ok
            if k > 1
                dt_k   = max(t_vec(k) - t_vec(k-1), 1e-6);
                dR     = S.R(:, :, k-1).' * Rk;
                W_skew = 0.5 * (dR - dR.');
                omega  = [W_skew(3,2); W_skew(1,3); W_skew(2,1)] / dt_k;
            else
                omega = zeros(3, 1);
            end
            aTdot        = 0;
            S.rate_fd(k) = true;
        end
    end

    vB_k = Rk.' * va;
    aa_k = aero_accel(vB_k, P);
    a_rec(k, :) = (g + aT * Rk(:, 1) + Rk * aa_k).';
    coord(k)    = abs(vB_k(2)) / max(norm(vB_k), 1e-9);

    S.R(:, :, k)   = Rk;
    S.q(k, :)      = quat_from_R(Rk).';
    S.aT(k)        = aT;
    S.aTdot(k)     = aTdot;
    S.omega(k, :)  = omega.';
    S.alpha(k)     = alpha;
    S.gamma(k)     = gamma;
    S.vB(k, :)     = vB_k.';

    R_prev       = Rk;
    alpha_prev   = alpha;
    gamma_prev   = gamma;
    prev_yb_free = yb_free;
end

S.recon_err = max(abs(a_rec(:) - a(:)));
S.coord_err = max(coord);

% Gimbal-safe heading channel
xb_h    = squeeze(S.R(1:2, 1, :));
psi_raw = atan2(xb_h(2, :), xb_h(1, :));
h_mag   = hypot(xb_h(1, :), xb_h(2, :));

psi     = zeros(N, 1);
last    = hdg0;
dt_avg  = max(mean(diff(t_vec)), 1e-4);
maxstep = deg2rad(3) * (dt_avg * P.fs);
for k = 1:N
    if h_mag(k) > 0.25
        step = wrap_angle(psi_raw(k) - last);
        if abs(step) > maxstep, step = sign(step) * maxstep; end
        last = last + step;
    end
    psi(k) = last;
end

psi_u    = unwrap(psi);
S.psi    = wrap_angle(psi_u);
S.psidot = gradient(psi_u, t_vec);
end

%% =====================================================================
%% Local Analytic Aerodynamic & Kinematic Helpers
%% =====================================================================
function [CL, CD, dCL, dCD] = airfoil_coeffs(alpha, P)
ae = alpha - P.aero.alpha_0;
c1 = P.aero.CL_c1;
c2 = P.aero.CL_c2;
dC = P.aero.CD_max - P.aero.CD0;

CL = c1 * sin(2*ae) + c2 * sin(4*ae);
CD = P.aero.CD0 + dC * sin(ae)^2;
if nargout > 2
    dCL = 2*c1 * cos(2*ae) + 4*c2 * cos(4*ae);
    dCD = dC * sin(2*ae);
end
end

function [aa, J] = aero_accel(vB, P)
vB = vB(:);
V2 = vB(1)^2 + vB(2)^2 + vB(3)^2;
if V2 < 1e-18
    aa = zeros(3, 1);
    if nargout > 1, J = zeros(3); end
    return;
end

if strcmpi(P.aero.mode, 'airfoil')
    al = atan2(vB(3), vB(1));
    ca = cos(al); sa = sin(al);
    q0 = 0.5 * P.aero.rho * P.aero.S / P.m;
    [CL, CD, dCL, dCD] = airfoil_coeffs(al, P);

    cx = -CD * ca + CL * sa;
    cz = -CD * sa - CL * ca;
    aa = (q0 * V2) * [cx; 0; cz];

    if nargout > 1
        dcx  = (-dCD + CL) * ca + (CD + dCL) * sa;
        dcz  = (-dCD + CL) * sa - (CD + dCL) * ca;
        Vxz2 = max(vB(1)^2 + vB(3)^2, 1e-12);
        J    = 2 * q0 * ([cx; 0; cz] * vB.') ...
             + (q0 * V2 / Vxz2) * ([dcx; 0; dcz] * [-vB(3), 0, vB(1)]);
    end
else
    V  = sqrt(V2);
    kD = P.aero.c_DV + P.aero.c_Lw_delta * P.aero.delta_sum_trim;
    kL = P.aero.c_LV;
    sL = P.aero.lift_sign;
    aa = (-kD * V * vB + sL * kL * V * [-vB(3); 0; vB(1)]) / P.m;
    if nargout > 1
        S3  = V * eye(3) + (vB * vB.') / V;
        R90 = [0 0 -1; 0 0 0; 1 0 0];
        J   = (-kD * S3 + sL * kL * R90 * S3) / P.m;
    end
end
end

function fa = aero_accel_inertial(va, yb, P, use_lift)
V = norm(va);
if V < 1e-12, fa = zeros(3, 1); return; end
kD   = P.aero.c_DV + P.aero.c_Lw_delta * P.aero.delta_sum_trim;
kL   = P.aero.c_LV;
sL   = P.aero.lift_sign;
vhat = va / V;
fa   = (-kD * V^2 * vhat + sL * kL * V^2 * cross(vhat, yb) * use_lift) / P.m;
end

function [F, dF] = aero_F(alpha, V2, G, gamma, P)
q  = 0.5 * P.aero.rho * P.aero.S * V2 / P.m;
ca = cos(alpha); sa = sin(alpha);
[CL, CD, dCL, dCD] = airfoil_coeffs(alpha, P);
az  = q * (-CD * sa - CL * ca);
daz = q * ((-dCD + CL) * sa - (CD + dCL) * ca);
F   = G * sin(gamma - alpha) + az;
dF  = -G * cos(gamma - alpha) + daz;
end

function alpha = solve_alpha(V2, G, gamma, al_init, P)
% Damped Newton locked to positive-thrust branch (cos(gamma - alpha) > 0)
al = al_init;
for it = 1:18
    [F, dF] = aero_F(al, V2, G, gamma, P);
    if abs(F) < 1e-10 && cos(gamma - al) > -0.1
        alpha = al;
        return;
    end
    if abs(dF) < 1e-10, break; end
    step = max(min(F / dF, 0.35), -0.35);
    al   = wrap_angle(al - step);
end

% Fallback scan restricted strictly to positive-thrust half-circle
grid  = linspace(-pi, pi, 73);
best  = al_init;
bestd = inf;
Fa    = aero_F(grid(1), V2, G, gamma, P);
for k = 1:numel(grid)-1
    Fb = aero_F(grid(k+1), V2, G, gamma, P);
    if Fa * Fb <= 0
        lo = grid(k); hi = grid(k+1); Flo = Fa;
        for it = 1:28
            mid = 0.5 * (lo + hi);
            Fm  = aero_F(mid, V2, G, gamma, P);
            if Fm * Flo <= 0, hi = mid; else, lo = mid; Flo = Fm; end
        end
        cand = 0.5 * (lo + hi);
        if cos(gamma - cand) > 0
            d = abs(wrap_angle(cand - al_init));
            if d < bestd, bestd = d; best = cand; end
        end
    end
    Fa = Fb;
end
alpha = best;
end

function [omega, aTdot, ok] = rate_from_flat(R, acc, jer, vB, aT, P)
e1 = [1; 0; 0]; e2 = [0; 1; 0];
[aa, J] = aero_accel(vB, P);
b  = aT * e1 + aa;
M1 = [R * e1, -R * skew(b) + R * J * skew(vB)];
r1 = jer - R * (J * (R.' * acc));
M2 = [0, (-cross(vB, e2)).'];
r2 = -(e2.' * (R.' * acc));
M  = [M1; M2];
if rcond(M) < 1e-9
    omega = zeros(3, 1); aTdot = 0; ok = false; return;
end
sol   = M \ [r1; r2];
aTdot = sol(1);
omega = sol(2:4);
ok    = true;
end

function Rk = orthonormalize_triad(xb, yb, R_prev)
if norm(xb) < 1e-9, xb = R_prev(:, 1); end
xb = xb / norm(xb);
xb = xb - yb * (yb.' * xb);
if norm(xb) < 1e-6, Rk = R_prev; return; end
xb = xb / norm(xb);
yb = yb - xb * (xb.' * yb);
yb = yb / norm(yb);
Rk = [xb, yb, cross(xb, yb)];
end

function w = wrap_angle(a), w = atan2(sin(a), cos(a)); end
function s = sign_dot(a, b)
d = a(:).' * b(:);
if d < 0, s = -1; elseif d > 0, s = 1; else, s = 0; end
end
function E = rot_exp(alpha, axis)
axis = axis(:) / norm(axis);
K    = skew(axis);
E    = eye(3) + sin(alpha) * K + (1 - cos(alpha)) * (K * K);
end
function X = skew(x)
X = [0 -x(3) x(2); x(3) 0 -x(1); -x(2) x(1) 0];
end
function q = quat_from_R(R)
tr = trace(R);
if tr > 0
    s = sqrt(tr + 1) * 2;
    q = [0.25*s; (R(3,2)-R(2,3))/s; (R(1,3)-R(3,1))/s; (R(2,1)-R(1,2))/s];
elseif (R(1,1) > R(2,2)) && (R(1,1) > R(3,3))
    s = sqrt(1 + R(1,1) - R(2,2) - R(3,3)) * 2;
    q = [(R(3,2)-R(2,3))/s; 0.25*s; (R(1,2)+R(2,1))/s; (R(1,3)+R(3,1))/s];
elseif R(2,2) > R(3,3)
    s = sqrt(1 + R(2,2) - R(1,1) - R(3,3)) * 2;
    q = [(R(1,3)-R(3,1))/s; (R(1,2)+R(2,1))/s; 0.25*s; (R(2,3)+R(3,2))/s];
else
    s = sqrt(1 + R(3,3) - R(1,1) - R(2,2)) * 2;
    q = [(R(2,1)-R(1,2))/s; (R(1,3)+R(3,1))/s; (R(2,3)+R(3,2))/s; 0.25*s];
end
if q(1) < 0, q = -q; end
q = q / norm(q);
end