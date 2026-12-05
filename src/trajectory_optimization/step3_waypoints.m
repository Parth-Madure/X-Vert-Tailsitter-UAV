function M = step3_waypoints(kind, opt)
%STEP3_WAYPOINTS  Generate continuous 5-phase 3D NED waypoints with smooth
%                 vertical-to-cruise curved transitions.
%
%   Supported mission kinds:
%       'circle'     : climb -> curved takeoff -> 2 rounds at z_alt -> curved landing to [0,0,0]
%       'lemniscate' : climb -> curved takeoff -> 2 rounds at z_alt -> curved landing to [0,0,0]
%       'line'       : climb -> forward transition -> straight cruise -> backtransition -> descent
%
%   Segment phase IDs (M.seg_phase):
%       1 = vertical climb    | 2 = curved transition into cruise
%       3 = level cruise      | 4 = curved backtransition (flare-out)
%       5 = vertical descent

if nargin < 1 || isempty(kind), kind = 'circle'; end
if nargin < 2 || isempty(opt),  opt  = struct(); end

% ---- Default geometry & transition parameters ---------------------------
opt = fill_default(opt, 'R',            15);    % [m]   circle radius
opt = fill_default(opt, 'Ax',           20);    % [m]   lemniscate x half-width
opt = fill_default(opt, 'Ay',           28);    % [m]   lemniscate y scale (fuller lobes)
opt = fill_default(opt, 'z_alt',        -10);   % [m]   cruise altitude (NED)
opt = fill_default(opt, 'z_clear_frac', 0.35);  %       vertical ground clearance fraction (3.5 m)
opt = fill_default(opt, 'th_trans_deg', 40);    % [deg] angular span of takeoff/landing curve
opt = fill_default(opt, 'n_vert',       2);     %       vertical climb/descent segments
opt = fill_default(opt, 'n_trans',      4);     %       curved transition segments per end
opt = fill_default(opt, 'n_lap',        20);    %       circle waypoint density per round
opt = fill_default(opt, 'n_lem',        24);    %       lemniscate waypoint density per round
opt = fill_default(opt, 'n_laps',       2);     %       2 rounds (1 extra full round at z_alt before landing)
opt = fill_default(opt, 'v_vert',       2.5);   % [m/s] initial climb/descent speed
opt = fill_default(opt, 'v_cruise',     5.0);   % [m/s] initial cruise speed
opt = fill_default(opt, 'x_cruise',     60);    % [m]   total pad-to-pad distance for 'line'
opt = fill_default(opt, 'x_trans',      10);    % [m]   horizontal length of each line transition arc
opt = fill_default(opt, 'n_line',       8);     %       straight-line cruise segments

switch lower(kind)
    case 'circle'
        [Q, seg_phase, has_vert, meta] = build_curved_circle(opt);
    case {'lemniscate', 'laminiscate', 'figure8'}
        [Q, seg_phase, has_vert, meta] = build_curved_lemniscate(opt);
    case {'line', 'straight', 'vtol_line'}
        [Q, seg_phase, has_vert, meta] = build_curved_line(opt);
    otherwise
        error('step3_waypoints: unknown mission ''%s'' (circle | lemniscate | line).', kind);
end

% ---- Boundary conditions (rest on pad at start and end) -----------------
bc = struct();
bc.p0 = Q(:, 1);    bc.v0 = [0;0;0];  bc.a0 = [0;0;0];  bc.j0 = [0;0;0];
bc.pf = Q(:, end);  bc.vf = [0;0;0];  bc.af = [0;0;0];  bc.jf = [0;0;0];

assert(norm(bc.p0) < 1e-9, 'Mission must start on pad [0;0;0].');
assert(all(isfinite(Q(:))), 'Waypoints contain non-finite entries.');

% ---- Segment arc lengths & normalized local curvature -------------------
dQ    = diff(Q, 1, 2);
L_seg = sqrt(sum(dQ.^2, 1));
u_tan = dQ ./ max(L_seg, 1e-9);
nS    = numel(L_seg);

kappa = zeros(1, nS);
for m = 1:nS
    ang = 0;
    if m > 1
        ang = ang + acos(min(max(dot(u_tan(:,m-1), u_tan(:,m)), -1), 1));
    end
    if m < nS
        ang = ang + acos(min(max(dot(u_tan(:,m), u_tan(:,m+1)), -1), 1));
    end
    kappa(m) = ang / max(L_seg(m), 1e-6);
end
kappa_norm = zeros(1, nS);
cr_idx = (seg_phase == 3);
if any(cr_idx) && max(kappa(cr_idx)) > 1e-6
    kappa_norm(cr_idx) = kappa(cr_idx) / max(kappa(cr_idx));
end

meta.kind     = lower(kind);
meta.z_alt    = opt.z_alt;
meta.v_vert   = opt.v_vert;
meta.v_cruise = opt.v_cruise;
meta.nwp      = size(Q, 2);
meta.path_len = sum(L_seg);

M = struct('Q', Q, 'bc', bc, 'seg_phase', seg_phase, ...
           'L_seg', L_seg, 'kappa_norm', kappa_norm, ...
           'has_vertical', has_vert, 'meta', meta);
end

%% =====================================================================
function [Q, seg_phase, has_vert, meta] = build_curved_circle(o)
xy_fn = @(th) [-o.R + o.R*cos(th); o.R*sin(th)];
[Q, seg_phase] = build_filleted_loop(xy_fn, o, o.n_lap);
has_vert = true;
meta = struct('R', o.R, 'n_laps', o.n_laps, 'profile', 'curved_transition_circle');
end

function [Q, seg_phase, has_vert, meta] = build_curved_lemniscate(o)
xy_fn = @(th) [o.Ax * sin(th) ./ (1 + cos(th).^2); ...
               o.Ay * (sin(th) .* cos(th)) ./ (1 + cos(th).^2)];
[Q, seg_phase] = build_filleted_loop(xy_fn, o, o.n_lem);
has_vert = true;
meta = struct('Ax', o.Ax, 'Ay', o.Ay, 'n_laps', o.n_laps, ...
              'profile', 'curved_transition_lemniscate');
end

function [Q, seg_phase] = build_filleted_loop(xy_fn, o, n_per_lap)
% 1. Vertical climb [0,0,0] -> [0,0,z_cl]
% 2. Curved takeoff fillet over [0, th_tr] reaching z_alt tangentially
% 3. Flat cruise at constant z_alt over [th_tr, 2*pi*n_laps - th_tr]
%    (with n_laps = 2, completes one full extra round at z_alt)
% 4. Symmetric curved descent fillet over [2*pi*n_laps - th_tr, 2*pi*n_laps]
% 5. Vertical touchdown [0,0,z_cl] -> [0,0,0]

n_v    = max(2, round(o.n_vert));
n_tr   = max(3, round(o.n_trans));
th_tr  = deg2rad(min(max(o.th_trans_deg, 20), 65));
th_tot = 2*pi * max(1, round(o.n_laps));
z_cl   = o.z_alt * min(max(o.z_clear_frac, 0.15), 0.60);

% 1. Takeoff (vertical climb)
z1 = linspace(0, z_cl, n_v + 1);
Q1 = [zeros(1, n_v); zeros(1, n_v); z1(1:end-1)];

% 2. Curved takeoff transition
phi   = linspace(0, pi/2, n_tr + 1);
th_up = th_tr * (1 - cos(phi));
z_up  = z_cl + (o.z_alt - z_cl) * sin(phi);
xy_up = xy_fn(th_up);
Q2    = [xy_up(:, 1:end-1); z_up(1:end-1)];

% 3. Flat cruise rounds at constant altitude z = z_alt
n_cr  = max(16, round(n_per_lap * (th_tot - 2*th_tr) / (2*pi)));
th_cr = linspace(th_tr, th_tot - th_tr, n_cr + 1);
xy_cr = xy_fn(th_cr);
Q3    = [xy_cr(:, 1:end-1); o.z_alt * ones(1, n_cr)];

% 4. Symmetric curved landing flare-out
psi   = linspace(0, pi/2, n_tr + 1);
th_dn = (th_tot - th_tr) + th_tr * sin(psi);
z_dn  = z_cl + (o.z_alt - z_cl) * cos(psi);
xy_dn = xy_fn(th_dn);
Q4    = [xy_dn(:, 1:end-1); z_dn(1:end-1)];

% 5. Vertical touchdown back on launch pad [0,0,0]
z5 = linspace(z_cl, 0, n_v + 1);
Q5 = [zeros(1, n_v + 1); zeros(1, n_v + 1); z5];

Q = [Q1, Q2, Q3, Q4, Q5];
Q(:, 1)   = [0; 0; 0];
Q(:, end) = [0; 0; 0];

seg_phase = [1*ones(1, n_v), 2*ones(1, n_tr), 3*ones(1, n_cr), ...
             4*ones(1, n_tr), 5*ones(1, n_v)];
end

function [Q, seg_phase, has_vert, meta] = build_curved_line(o)
n_v  = max(2, round(o.n_vert));
n_tr = max(4, round(o.n_trans));
n_cr = max(6, round(o.n_line));

z_cl = o.z_alt * min(max(o.z_clear_frac, 0.15), 0.60);
x_tr = min(max(o.x_trans, 4.0), 0.35 * o.x_cruise);

z1 = linspace(0, z_cl, n_v + 1);
Q1 = [zeros(1, n_v); zeros(1, n_v); z1(1:end-1)];

phi = linspace(0, pi/2, n_tr + 1);
x2  = x_tr * (1 - cos(phi));
z2  = z_cl + (o.z_alt - z_cl) * sin(phi);
Q2  = [x2(1:end-1); zeros(1, n_tr); z2(1:end-1)];

x3 = linspace(x_tr, o.x_cruise - x_tr, n_cr + 1);
Q3 = [x3(1:end-1); zeros(1, n_cr); o.z_alt * ones(1, n_cr)];

psi = linspace(0, pi/2, n_tr + 1);
x4  = (o.x_cruise - x_tr) + x_tr * sin(psi);
z4  = z_cl + (o.z_alt - z_cl) * cos(psi);
Q4  = [x4(1:end-1); zeros(1, n_tr); z4(1:end-1)];

z5 = linspace(z_cl, 0, n_v + 1);
Q5 = [o.x_cruise * ones(1, n_v + 1); zeros(1, n_v + 1); z5];

Q = [Q1, Q2, Q3, Q4, Q5];
Q(:, 1)   = [0; 0; 0];
Q(:, end) = [o.x_cruise; 0; 0];

seg_phase = [1*ones(1, n_v), 2*ones(1, n_tr), 3*ones(1, n_cr), ...
             4*ones(1, n_tr), 5*ones(1, n_v)];
has_vert  = true;
meta = struct('x_cruise', o.x_cruise, 'x_trans', x_tr, ...
              'profile', 'vtol_straight_line_5phase');
end

function s = fill_default(s, f, v)
if ~isfield(s, f) || isempty(s.(f)), s.(f) = v; end
end