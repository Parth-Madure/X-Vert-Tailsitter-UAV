function RP = step6_plot_and_export(RP, P, opt)
%STEP6_PLOT_AND_EXPORT  Export 14x1 ref_14_ts timeseries to base workspace and
%                       Trajectory_timeseries, and save clean plots to
%                       mission-specific image folders.

if nargin < 2 || isempty(P),   P   = RP.params; end
if nargin < 3 || isempty(opt), opt = struct();  end
if ~isfield(opt, 'plot'), opt.plot = true; end

t = double(RP.time(:));
N = numel(t);

%% 1. Resolve Output Folders
ts_dir = P.paths.ts_dir;
switch lower(RP.meta.kind)
    case 'circle'
        img_dir = P.paths.img_circle;
    case {'lemniscate', 'laminiscate', 'figure8'}
        img_dir = P.paths.img_lemniscate;
    case {'line', 'straight', 'vtol_line'}
        img_dir = P.paths.img_line;
    otherwise
        img_dir = fullfile(P.paths.img_root, [RP.meta.kind '_traj_images']);
end
if ~exist(ts_dir,  'dir'), mkdir(ts_dir);  end
if ~exist(img_dir, 'dir'), mkdir(img_dir); end

%% 2. Build Strict 14x1 ref_14_ts Timeseries & Backup Structure
vx = double(RP.v(:, 1));  vy = double(RP.v(:, 2));
ax = double(RP.a(:, 1));  ay = double(RP.a(:, 2));
vh = hypot(vx, vy);

idx_move = find(vh > 0.20, 1, 'first');
if isempty(idx_move)
    psi_init = 0.0;
else
    psi_init = atan2(vy(idx_move), vx(idx_move));
end

psi_raw  = zeros(N, 1);
last_psi = psi_init;
for k = 1:N
    if vh(k) > 0.20
        last_psi = atan2(vy(k), vx(k));
    end
    psi_raw(k) = last_psi;
end
psi_ref = unwrap(psi_raw);

s_w        = min(max((vh - 0.15) / 0.35, 0), 1);
blend      = s_w.^2 .* (3 - 2 * s_w);
psidot_ref = blend .* ((vx .* ay - vy .* ax) ./ max(vh.^2, 1e-4));

RP.psi    = psi_ref;
RP.psidot = psidot_ref;

ref_vec_data = zeros(14, 1, N);
ref_vec_data(1:3,   1, :) = reshape(double(RP.p.'),    3, 1, N);
ref_vec_data(4:6,   1, :) = reshape(double(RP.v.'),    3, 1, N);
ref_vec_data(7:9,   1, :) = reshape(double(RP.a.'),    3, 1, N);
ref_vec_data(10:12, 1, :) = reshape(double(RP.j.'),    3, 1, N);
ref_vec_data(13,    1, :) = reshape(psi_ref.',         1, 1, N);
ref_vec_data(14,    1, :) = reshape(psidot_ref.',      1, 1, N);

ref_14_ts = timeseries(ref_vec_data, t, 'Name', 'ref_14_ts');
ref_14_ts.DataInfo.Interpolation = tsdata.interpolation('linear');

L14      = squeeze(ref_vec_data).';
ref_vect = ref_14_ts;

ref_struct14.time               = t;
ref_struct14.signals.values     = L14.';
ref_struct14.signals.dimensions = 14;
ref_struct14.signals.label      = 'ref_14_ts';

RP.ref_14_ts    = ref_14_ts;
RP.ref_vect     = ref_vect;
RP.ref_struct14 = ref_struct14;
RP.legacy14     = L14;

%% 3. Assign to Base Workspace & Save Strictly in Trajectory_timeseries
assignin('base', 'ref_14_ts',    ref_14_ts);
assignin('base', 'ref_vect',     ref_vect);
assignin('base', 'ref_struct14', ref_struct14);
assignin('base', 'traj_plan',    RP);

tag = '';
if ~RP.audit.ok, tag = '_UNCERTIFIED'; end
if isfield(opt, 'outfile') && ~isempty(opt.outfile)
    base_name = opt.outfile;
else
    base_name = sprintf('ref_14_ts_%s', RP.meta.kind);
end

mat_path  = fullfile(ts_dir, [base_name tag '.mat']);
traj_plan = RP; %#ok<NASGU>
save(mat_path, 'ref_14_ts', 'ref_vect', 'ref_struct14', 'traj_plan');
RP.matfile = mat_path;

fprintf('Exported 14x1 timeseries ''ref_14_ts'' to base workspace (Tf = %.2f s, %d samples).\n', ...
        t(end), N);
fprintf('Saved .mat to: %s\n', mat_path);
fprintf('Simulink From Workspace: Data = ref_14_ts | Sample time = %.3f | Linear interpolation\n', 1/P.fs);

if ~opt.plot, return; end

%% 4. Clean Figures Saved Immediately to Mission Image Folder
alt = -RP.p(:, 3);
vn  = sqrt(sum(RP.v.^2, 2));
wn  = rad2deg(sqrt(sum(RP.omega.^2, 2)));
c_blue = [0, 0.2, 0.6];
c_red  = [0.7, 0, 0];

img1 = fullfile(img_dir, [base_name tag '_3D.png']);
img2 = fullfile(img_dir, [base_name tag '_diagnostics.png']);
img3 = fullfile(img_dir, [base_name tag '_ref14.png']);

% ---- Figure 1: 3D Trajectory Colored by Speed ---------------------------
f1 = figure('Name', ['3D Trajectory - ' RP.meta.kind], 'Color', 'w', 'Position', [80 120 880 620]);
ax1 = axes('Parent', f1);
surface(ax1, [RP.p(:,1) RP.p(:,1)], [RP.p(:,2) RP.p(:,2)], [alt alt], [vn vn], ...
        'FaceColor', 'none', 'EdgeColor', 'interp', 'LineWidth', 2.4); hold(ax1, 'on');
plot3(ax1, RP.Q(1,:), RP.Q(2,:), -RP.Q(3,:), 'ko', 'MarkerSize', 4.5, 'MarkerFaceColor', 'w');
plot3(ax1, RP.p(1,1), RP.p(1,2), alt(1), 'gs', 'MarkerSize', 9, 'MarkerFaceColor', 'g');
plot3(ax1, RP.p(end,1), RP.p(end,2), alt(end), 'rx', 'MarkerSize', 11, 'LineWidth', 2);
cb = colorbar(ax1); ylabel(cb, 'Speed $|v|$ [m/s]', 'Interpreter', 'latex');
xlabel(ax1, '$x$ [m, North]', 'Interpreter', 'latex');
ylabel(ax1, '$y$ [m, East]',  'Interpreter', 'latex');
zlabel(ax1, 'Altitude $-z$ [m]', 'Interpreter', 'latex');
title(ax1, sprintf('3D Trajectory (%s), $T_f = %.2f$ s, Path $= %.1f$ m', ...
      RP.meta.kind, RP.audit.Tf, RP.audit.path_len), 'Interpreter', 'latex');
legend(ax1, 'Trajectory (Speed)', 'Waypoints', 'Start', 'End', 'Location', 'northwest');
grid(ax1, 'on'); axis(ax1, 'equal'); view(ax1, 42, 28);
save_fig_safe(f1, img1);

% ---- Figure 2: Flight & Feasibility Diagnostics -------------------------
f2 = figure('Name', ['Diagnostics - ' RP.meta.kind], 'Color', 'w', 'Position', [120 80 1180 720]);

ax = subplot(2, 3, 1, 'Parent', f2);
plot(ax, RP.p(:,1), RP.p(:,2), '-', 'Color', c_blue, 'LineWidth', 1.5); hold(ax, 'on');
plot(ax, RP.Q(1,:), RP.Q(2,:), 'ko', 'MarkerSize', 3.5);
xlabel(ax, '$x$ [m]', 'Interpreter', 'latex'); ylabel(ax, '$y$ [m]', 'Interpreter', 'latex');
title(ax, 'Ground Track', 'Interpreter', 'latex'); grid(ax, 'on'); axis(ax, 'equal');

ax = subplot(2, 3, 2, 'Parent', f2);
plot(ax, t, alt, '-', 'Color', c_blue, 'LineWidth', 1.5); hold(ax, 'on');
yline(ax, 0, ':', 'Color', c_red, 'LineWidth', 1.2);
xlabel(ax, '$t$ [s]', 'Interpreter', 'latex'); ylabel(ax, 'Altitude [m]', 'Interpreter', 'latex');
title(ax, 'Altitude Profile', 'Interpreter', 'latex'); grid(ax, 'on');

ax = subplot(2, 3, 3, 'Parent', f2);
plot(ax, t, vn, '-', 'Color', c_blue, 'LineWidth', 1.5); hold(ax, 'on');
yline(ax, P.lim.v_max, ':', 'Color', c_red, 'LineWidth', 1.4);
yline(ax, P.lim.v_vert_max, '--', 'Color', [0.3 0.3 0.3], 'LineWidth', 1.0);
xlabel(ax, '$t$ [s]', 'Interpreter', 'latex'); ylabel(ax, '$|v|$ [m/s]', 'Interpreter', 'latex');
title(ax, 'Speed Profile', 'Interpreter', 'latex');
legend(ax, '$|v|$', '$v_{\mathrm{cruise}}$ lim', '$v_{\mathrm{vert}}$ lim', ...
       'Interpreter', 'latex', 'Location', 'best'); grid(ax, 'on');

ax = subplot(2, 3, 4, 'Parent', f2);
plot(ax, t, RP.aT, '-', 'Color', c_blue, 'LineWidth', 1.5); hold(ax, 'on');
yline(ax, P.lim.aT_max, ':', 'Color', c_red, 'LineWidth', 1.4);
yline(ax, P.lim.aT_min, ':', 'Color', c_red, 'LineWidth', 1.4);
xlabel(ax, '$t$ [s]', 'Interpreter', 'latex'); ylabel(ax, '$a_T$ [m/s$^2$]', 'Interpreter', 'latex');
title(ax, 'Thrust Acceleration', 'Interpreter', 'latex'); grid(ax, 'on');

ax = subplot(2, 3, 5, 'Parent', f2);
plot(ax, t, wn, '-', 'Color', c_blue, 'LineWidth', 1.5); hold(ax, 'on');
yline(ax, rad2deg(P.lim.w_max), ':', 'Color', c_red, 'LineWidth', 1.4);
xlabel(ax, '$t$ [s]', 'Interpreter', 'latex'); ylabel(ax, '$|\omega|$ [deg/s]', 'Interpreter', 'latex');
title(ax, 'Body Angular Rate', 'Interpreter', 'latex'); grid(ax, 'on');

ax = subplot(2, 3, 6, 'Parent', f2);
plot(ax, t, rad2deg(RP.psi), '-', 'Color', c_blue, 'LineWidth', 1.5); hold(ax, 'on');
plot(ax, t, rad2deg(RP.alpha), ':', 'Color', c_red, 'LineWidth', 1.3);
xlabel(ax, '$t$ [s]', 'Interpreter', 'latex'); ylabel(ax, 'Angle [deg]', 'Interpreter', 'latex');
title(ax, 'Heading $\psi$ \& AoA $\alpha$', 'Interpreter', 'latex');
legend(ax, '$\psi$', '$\alpha$', 'Interpreter', 'latex', 'Location', 'best'); grid(ax, 'on');
save_fig_safe(f2, img2);

% ---- Figure 3: 14x1 ref_14_ts Channels ----------------------------------
f3 = figure('Name', ['14x1 ref_14_ts - ' RP.meta.kind], 'Color', 'w', 'Position', [160 60 1150 780]);
ch_labels = {'$x_{\mathrm{ref}}$ [m]', '$y_{\mathrm{ref}}$ [m]', '$z_{\mathrm{ref}}$ [m]', ...
             '$v_x$ [m/s]', '$v_y$ [m/s]', '$v_z$ [m/s]', ...
             '$a_x$ [m/s$^2$]', '$a_y$ [m/s$^2$]', '$a_z$ [m/s$^2$]', ...
             '$j_x$ [m/s$^3$]', '$j_y$ [m/s$^3$]', '$j_z$ [m/s$^3$]', ...
             '$\psi_{\mathrm{ref}}$ [rad]', '$\dot{\psi}_{\mathrm{ref}}$ [rad/s]'};
for k = 1:14
    ax = subplot(5, 3, k, 'Parent', f3);
    plot(ax, t, L14(:, k), '-', 'Color', c_blue, 'LineWidth', 1.1);
    ylabel(ax, ch_labels{k}, 'Interpreter', 'latex');
    if k >= 12, xlabel(ax, '$t$ [s]', 'Interpreter', 'latex'); end
    grid(ax, 'on');
end
sgtitle(f3, sprintf('14x1 ref\\_14\\_ts Signal Channels (%s)', RP.meta.kind));
save_fig_safe(f3, img3);

RP.img_files = {img1, img2, img3};
fprintf('Saved plots to: %s\n', img_dir);
end

%% =====================================================================
function save_fig_safe(fig, filepath)
if ~isgraphics(fig, 'figure')
    warning('step6_plot_and_export: figure handle invalid/closed; skipped saving %s.', filepath);
    return;
end
drawnow;
try
    if exist('exportgraphics', 'file') == 2
        exportgraphics(fig, filepath, 'Resolution', 200);
    else
        saveas(fig, filepath);
    end
catch err
    warning('step6_plot_and_export: could not save %s (%s).', filepath, err.message);
end
end