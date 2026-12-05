function R = run_simulink_tracking(mission, matfile, playback_speed)
%RUN_SIMULINK_TRACKING  Format ref_14_ts, simulate Simulink_INDI_model,
%                       render clean X-Vert 3D flight animation, and save video.
%
%   R = run_simulink_tracking()                      % default: 'circle', 1x real-time
%   R = run_simulink_tracking('circle')              % newest circle .mat
%   R = run_simulink_tracking('lemniscate')          % newest lemniscate .mat
%   R = run_simulink_tracking('circle', 'file.mat', 1.5)

if nargin < 1 || isempty(mission),        mission        = 'circle'; end
if nargin < 2,                            matfile        = '';       end
if nargin < 3 || isempty(playback_speed), playback_speed = 1.0;      end

%% 1. Project Paths
proj_root  = 'D:\Academics\Projects\UAV_Trajectory_Optimization';
ts_dir     = fullfile(proj_root, 'Trajectory_timeseries');
model_dir  = fullfile(proj_root, 'Simulink_model');
video_dir  = fullfile(model_dir, 'Videos_path_tracking');
model_name = 'Simulink_INDI_model';
model_path = fullfile(model_dir, [model_name '.slx']);

if ~exist(video_dir, 'dir'), mkdir(video_dir); end
assert(isfile(model_path), 'Model not found: %s', model_path);

%% 2. Locate Trajectory .mat File & Enforce 14x1 ref_14_ts Format
if isempty(matfile)
    mat_path = find_latest_traj(ts_dir, mission);
else
    if exist(matfile, 'file') == 2
        mat_path = matfile;
    else
        mat_path = fullfile(ts_dir, matfile);
    end
end
assert(exist(mat_path, 'file') == 2, 'Trajectory file not found: %s', mat_path);
fprintf('Loading reference: %s\n', mat_path);

[ref_14_ts, t_ref, L14, was_updated] = load_and_format_ref14(mat_path);
if was_updated
    save(mat_path, 'ref_14_ts', '-append');
    fprintf('Updated %s with 14x1 timeseries ''ref_14_ts''.\n', mat_path);
end

assignin('base', 'ref_14_ts', ref_14_ts);
Tf = t_ref(end);
fprintf('Assigned 14x1 timeseries ''ref_14_ts'' to base workspace (Tf = %.2f s, %d samples).\n', ...
        Tf, numel(t_ref));

%% 3. Run Simulink_INDI_model for Trajectory Duration
addpath(model_dir);
if ~bdIsLoaded(model_name)
    load_system(model_path);
end

fprintf('Running %s for StopTime = %.2f s...\n', model_name, Tf);
t_tic  = tic;
simOut = sim(model_name, ...
             'StopTime',     sprintf('%.6f', Tf), ...
             'SrcWorkspace', 'base');
fprintf('Simulation completed in %.2f s.\n', toc(t_tic));

%% 4. Extract 22-State Vector from out_states
% state_vec = [p(1:3); v(4:6); xi(7:10); omega_b(11:13); a_b(14:16); v_dot(17:19); omega_dot(20:22)]
[t_sim, X_sim] = extract_out_states(simOut, t_ref);

p_sim  = X_sim(:, 1:3);
v_sim  = X_sim(:, 4:6);
xi_sim = X_sim(:, 7:10);     % quaternion [w x y z]

p_ref_i = interp1(t_ref, L14(:, 1:3), t_sim, 'linear', 'extrap');
v_ref_i = interp1(t_ref, L14(:, 4:6), t_sim, 'linear', 'extrap');
e_p     = sqrt(sum((p_sim - p_ref_i).^2, 2));
e_v     = sqrt(sum((v_sim - v_ref_i).^2, 2));

fprintf('\n========== SIMULINK TRACKING SUMMARY (%s) ==========\n', mission);
fprintf('Sim duration : %.2f / %.2f s (%d samples)\n', t_sim(end), Tf, numel(t_sim));
fprintf('Position err : max = %.3f m   | RMSE = %.3f m\n', max(e_p), sqrt(mean(e_p.^2)));
fprintf('Velocity err : max = %.3f m/s | RMSE = %.3f m/s\n', max(e_v), sqrt(mean(e_v.^2)));
fprintf('====================================================\n\n');

if max(e_p) > 25
    warning(['Large tracking error detected (max |e_p| = %.1f m). ' ...
             'Camera bounds remain anchored to the planned trajectory so the scene stays readable.'], max(e_p));
end

%% 5. Live 3D X-Vert Flight Animation & MP4 Export
[~, base_tag] = fileparts(mat_path);
vid_base = fullfile(video_dir, sprintf('tracking_%s_%s', lower(mission), base_tag));
vid_path = animate_uav_and_record(L14(:, 1:3), t_sim, p_sim, xi_sim, ...
                                  vid_base, playback_speed);

R = struct('t_sim', t_sim, 'X_sim', X_sim, 't_ref', t_ref, 'L14', L14, ...
           'e_p', e_p, 'e_v', e_v, 'ref_14_ts', ref_14_ts, 'video_file', vid_path);
end

%% =====================================================================
%% Helper 1: Locate Latest Mission .mat File (Prefers Certified)
%% =====================================================================
function mat_path = find_latest_traj(ts_dir, mission)
files = dir(fullfile(ts_dir, sprintf('*%s*.mat', lower(mission))));
if isempty(files)
    error('No *%s*.mat file found in %s.', mission, ts_dir);
end
is_uncert = contains({files.name}, 'UNCERTIFIED', 'IgnoreCase', true);
if any(~is_uncert)
    files = files(~is_uncert);
end
[~, idx] = max([files.datenum]);
mat_path = fullfile(ts_dir, files(idx).name);
end

%% =====================================================================
%% Helper 2: Verify & Convert Saved Reference to 14x1 ref_14_ts
%% =====================================================================
function [ref_14_ts, t, L14, updated] = load_and_format_ref14(mat_path)
D = load(mat_path);
updated = false;

if isfield(D, 'ref_14_ts') && isa(D.ref_14_ts, 'timeseries')
    ts0 = D.ref_14_ts;
    sz  = size(ts0.Data);
    if numel(sz) == 3 && sz(1) == 14 && sz(2) == 1
        ref_14_ts = ts0;
        t   = double(ts0.Time(:));
        L14 = double(squeeze(ts0.Data).');   % N x 14
        return;
    end
end

if isfield(D, 'ref_14_ts') && isa(D.ref_14_ts, 'timeseries')
    t   = double(D.ref_14_ts.Time(:));
    L14 = normalize_to_Nx14(D.ref_14_ts.Data);
elseif isfield(D, 'ref_vect') && isa(D.ref_vect, 'timeseries')
    t   = double(D.ref_vect.Time(:));
    L14 = normalize_to_Nx14(D.ref_vect.Data);
elseif isfield(D, 'ref_struct14')
    t   = double(D.ref_struct14.time(:));
    L14 = normalize_to_Nx14(D.ref_struct14.signals.values);
elseif isfield(D, 'traj_plan')
    TP  = D.traj_plan;
    t   = double(TP.time(:));
    L14 = double([TP.p, TP.v, TP.a, TP.j, TP.psi, TP.psidot]);
elseif isfield(D, 'ref')
    RP  = D.ref;
    t   = double(RP.time(:));
    L14 = double([RP.p, RP.v, RP.a, RP.j, RP.psi, RP.psidot]);
else
    error('Could not find trajectory reference data inside %s.', mat_path);
end

N = numel(t);
assert(size(L14, 1) == N && size(L14, 2) == 14, ...
       'Extracted reference must be N x 14; got %s.', mat2str(size(L14)));

ref_14_ts = timeseries(reshape(L14.', 14, 1, N), t, 'Name', 'ref_14_ts');
ref_14_ts.DataInfo.Interpolation = tsdata.interpolation('linear');
updated = true;
end

function L14 = normalize_to_Nx14(raw)
raw = double(raw);
if ndims(raw) == 3, raw = squeeze(raw); end
if size(raw, 2) == 14
    L14 = raw;
elseif size(raw, 1) == 14
    L14 = raw.';
else
    error('Expected 14-channel reference data, got size %s.', mat2str(size(raw)));
end
end

%% =====================================================================
%% Helper 3: Extract 22-State out_states from Simulation Output
%% =====================================================================
function [t_sim, X_sim] = extract_out_states(simOut, t_ref)
raw = [];
if isa(simOut, 'Simulink.SimulationOutput')
    vars = simOut.who;
    if any(strcmp(vars, 'out_states'))
        raw = simOut.get('out_states');
    end
end
if isempty(raw) && evalin('base', 'exist(''out_states'', ''var'')')
    raw = evalin('base', 'out_states');
end
assert(~isempty(raw), 'Could not find ''out_states'' in SimulationOutput or base workspace.');

t_sim = [];
if isa(raw, 'timeseries')
    t_sim = double(raw.Time(:));
    data  = double(raw.Data);
elseif isstruct(raw) && isfield(raw, 'signals')
    t_sim = double(raw.time(:));
    data  = double(raw.signals.values);
else
    data  = double(raw);
end

if ndims(data) == 3, data = squeeze(data); end
if size(data, 2) == 22
    X_sim = data;
elseif size(data, 1) == 22
    X_sim = data.';
else
    error('out_states must have 22 state channels, got size %s.', mat2str(size(data)));
end

if isempty(t_sim)
    dt    = mean(diff(t_ref));
    t_sim = (0:size(X_sim, 1)-1).' * dt;
end
t_sim = t_sim(:);
end

%% =====================================================================
%% Helper 4: Clean X-Vert 3D Flight Animation & Video Recording
%% =====================================================================
function vid_path = animate_uav_and_record(p_ref, t_sim, p_sim, xi_sim, ...
                                           vid_base, playback_speed)
fps   = 30;
t_end = t_sim(end);
t_frames = (0 : (playback_speed / fps) : t_end).';
if t_frames(end) < t_end
    t_frames(end+1) = t_end;
end
nF = numel(t_frames);

idx_f = interp1(t_sim, (1:numel(t_sim)).', t_frames, 'nearest', 'extrap');
idx_f = max(1, min(numel(t_sim), round(idx_f)));

% Base-MATLAB span calculation (no toolbox required)
span_x = max(p_ref(:,1)) - min(p_ref(:,1));
span_y = max(p_ref(:,2)) - min(p_ref(:,2));
span_z = max(-p_ref(:,3)) - min(-p_ref(:,3));
span   = max([span_x, span_y, span_z, 10]);

% Airframe size scaled cleanly to the 3D bounding box (matches reference video)
uav_scale = 0.13 * span;
meshB     = build_xvert_mesh(uav_scale);

% ---- Clean Single-Viewport White Figure ---------------------------------
fig = figure('Name', 'X-Vert Tailsitter Flight', ...
             'Color', 'w', 'Position', [120 80 960 720], 'Resize', 'off');
ax  = axes('Parent', fig, 'Color', 'w', 'FontSize', 10);
hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on'); axis(ax, 'equal');

% Subtle reference trajectory so tracking accuracy is clear without clutter
plot3(ax, p_ref(:,1), p_ref(:,2), -p_ref(:,3), ':', ...
      'Color', [0.75 0.75 0.75], 'LineWidth', 1.2);

% Live flown trajectory: crisp dashed black line
h_trail = plot3(ax, NaN, NaN, NaN, 'k--', 'LineWidth', 1.3);

% X-Vert 3D patch geometry (blue flying wing + twin red-brown vertical fins)
h_wing = patch(ax, 'Vertices', zeros(size(meshB.wing_V, 2), 3), ...
               'Faces', meshB.wing_F, ...
               'FaceColor', [0.07 0.44 0.75], ...
               'EdgeColor', [0.10 0.10 0.10], ...
               'LineWidth', 0.9, 'FaceAlpha', 0.96);
h_finL = patch(ax, 'Vertices', zeros(size(meshB.finL_V, 2), 3), ...
               'Faces', [1 2 3 4], ...
               'FaceColor', [0.76 0.22 0.14], ...
               'EdgeColor', [0.10 0.10 0.10], ...
               'LineWidth', 0.8, 'FaceAlpha', 0.96);
h_finR = patch(ax, 'Vertices', zeros(size(meshB.finR_V, 2), 3), ...
               'Faces', [1 2 3 4], ...
               'FaceColor', [0.76 0.22 0.14], ...
               'EdgeColor', [0.10 0.10 0.10], ...
               'LineWidth', 0.8, 'FaceAlpha', 0.96);

% Anchor 3D box tightly around the planned trajectory (plus healthy sim margin)
valid_sim = all(isfinite(p_sim), 2) & (sqrt(sum(p_sim.^2, 2)) < 1.8 * span);
pts_box   = [p_ref; p_sim(valid_sim, :)];
pad_xy    = 0.22 * span;
xlim(ax, [min(pts_box(:,1)) - pad_xy, max(pts_box(:,1)) + pad_xy]);
ylim(ax, [min(pts_box(:,2)) - pad_xy, max(pts_box(:,2)) + pad_xy]);
zlim(ax, [min(-3, min(-pts_box(:,3)) - 1), max(-pts_box(:,3)) + 0.35 * max(span_z, 8)]);

xlabel(ax, 'North / X (m)', 'FontSize', 10);
ylabel(ax, 'East / Y (m)',  'FontSize', 10);
zlabel(ax, 'Up / -Z (m)',   'FontSize', 10);
h_title = title(ax, 'X-Vert Tailsitter Flight | Time: 0.00 s | Alt: 0.0 m', ...
                'FontSize', 12, 'FontWeight', 'bold', 'Color', 'k');

% Starting viewpoint matching reference video (North right, East left, Up vertical)
az0 = -45;
el0 = 26;
orbit_rate = 1.8;   % [deg/s] smooth cinematic 3D camera rotation (set 0 for fixed view)
view(ax, az0, el0);

% ---- Open VideoWriter ---------------------------------------------------
try
    vid_path = [vid_base '.mp4'];
    vw = VideoWriter(vid_path, 'MPEG-4');
    vw.Quality = 95;
catch
    vid_path = [vid_base '.avi'];
    vw = VideoWriter(vid_path, 'Motion JPEG AVI');
end
vw.FrameRate = fps;
open(vw);
cleanupObj = onCleanup(@() close(vw));

fprintf('Rendering live X-Vert video (%d frames @ %d fps) -> %s\n', nF, fps, vid_path);

% ---- Live Animation Loop ------------------------------------------------
for f = 1:nF
    if ~isvalid(fig), break; end
    k  = idx_f(f);
    tk = t_sim(k);
    pk = p_sim(k, :).';
    Rk = quat_to_R(xi_sim(k, :));

    % Update live dashed flown path
    set(h_trail, 'XData', p_sim(1:k, 1), ...
                 'YData', p_sim(1:k, 2), ...
                 'ZData', -p_sim(1:k, 3));

    % Update 3D X-Vert wing & vertical fins with exact quaternion attitude
    set(h_wing, 'Vertices', transform_pts(meshB.wing_V, Rk, pk).');
    set(h_finL, 'Vertices', transform_pts(meshB.finL_V, Rk, pk).');
    set(h_finR, 'Vertices', transform_pts(meshB.finR_V, Rk, pk).');

    % Update clean header title & smooth orbiting camera
    set(h_title, 'String', sprintf('X-Vert Tailsitter Flight | Time: %.2f s | Alt: %.1f m', ...
                                   tk, -pk(3)));
    if orbit_rate ~= 0
        view(ax, az0 + orbit_rate * tk, el0);
    end

    drawnow;
    writeVideo(vw, getframe(fig));
end

fprintf('Video saved successfully to: %s\n', vid_path);
end

%% =====================================================================
%% Helper 5: X-Vert Tailsitter 3D Geometry & Attitude Transforms
%% =====================================================================
function meshB = build_xvert_mesh(s)
% Body FRD: +x_b = nose/thrust, +y_b = right wing, +z_b = belly
% Swept blue flying wing with central trailing-edge cutout
wing_V = s * [ ...
    +0.52, -0.10, -0.44, -0.22, -0.44, -0.10;   % x_b
     0.00, +1.00, +1.00,  0.00, -1.00, -1.00;   % y_b
     0.00,  0.00,  0.00,  0.00,  0.00,  0.00];  % z_b
wing_F = [1 2 3 4 5 6];

% Twin symmetric vertical fins / motor pods (extending above & below wing)
finR_V = s * [ +0.18, -0.40, -0.40, +0.18;
               +0.42, +0.42, +0.42, +0.42;
               -0.36, -0.36, +0.36, +0.36];
finL_V = finR_V;
finL_V(2, :) = -finL_V(2, :);

meshB = struct('wing_V', wing_V, 'wing_F', wing_F, ...
               'finL_V', finL_V, 'finR_V', finR_V);
end

function P_plot = transform_pts(V_body, R, p_ned)
P_ned  = R * V_body + p_ned;
P_plot = [P_ned(1, :); P_ned(2, :); -P_ned(3, :)];
end

function R = quat_to_R(q)
% Quaternion [w x y z] -> body-to-inertial NED rotation matrix
q = q(:) / max(norm(q), 1e-12);
w = q(1); x = q(2); y = q(3); z = q(4);
R = [1 - 2*(y^2 + z^2),   2*(x*y - z*w),     2*(x*z + y*w);
     2*(x*y + z*w),       1 - 2*(x^2 + z^2), 2*(y*z - x*w);
     2*(x*z - y*w),       2*(y*z + x*w),     1 - 2*(x^2 + y^2)];
end