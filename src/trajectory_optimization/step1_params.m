function P = step1_params()
%STEP1_PARAMS  Centralized vehicle, aerodynamic, limit, path, and solver parameters.

%% 1. Environment & Rigid Body
P.g     = 9.81;                         % [m/s^2] gravity
P.g_vec = [0; 0; P.g];                  % [m/s^2] NED gravity vector
P.wind  = [0; 0; 0];                    % [m/s]   surrogate wind vector

P.m = 0.70;                             % [kg]    vehicle mass
P.J = diag([0.0216, 0.0070, 0.0216]);   % [kg*m^2] inertia tensor

%% 2. Aerodynamics (Smooth Analytic Airfoil for 0 to 10+ m/s)
P.aero.mode           = 'airfoil';
P.aero.rho            = 1.225;          % [kg/m^3]
P.aero.S              = 0.22;           % [m^2]   wing reference area
P.aero.alpha_0        = 0.0;            % [rad]   zero-lift angle
P.aero.CL_c1          = 1.00;           % primary lift harmonic
P.aero.CL_c2          = 0.25;           % secondary lift harmonic
P.aero.CD0            = 0.08;           % zero-lift drag
P.aero.CD_max         = 1.48;           % broadside drag

% Legacy velocity_only constants (used only if P.aero.mode = 'velocity_only')
P.aero.c_LV           = 0.29;
P.aero.c_DV           = 0.0;
P.aero.c_Lw_delta     = 0.18;
P.aero.delta_sum_trim = 0.0;
P.aero.lift_sign      = -1;

%% 3. Phase-Specific Physical Limits
P.lim.v_vert_max = 3.0;                 % [m/s]   brisk vertical climb/descent into transition
P.lim.v_max      = 5.5;                 % [m/s]   fast cruise speed cap (~5 m/s tracking)
P.lim.aT_min     = 0.5;                 % [m/s^2] positive thrust margin
P.lim.aT_max     = 12.0 / P.m;          % [m/s^2] 12 N plant thrust clamp (17.14)
P.lim.w_max      = deg2rad(300);        % [rad/s] max body angular rate
P.lim.eps_ss     = 0.15;                % [m/s^2] singularity guard ||a - g|| >= eps
P.lim.v_min      = 0.50;                % [m/s]   hover threshold
P.lim.gamma_min  = deg2rad(2);          % [rad]   parallel-vector threshold
P.lim.z_ground   = 0.05;                % [m]     max allowed NED z (ground plane)

%% 4. Sampling & Fast Optimizer Settings
P.fs            = 100;                  % [Hz] final export grid for Simulink
P.opt.K_seg     = 8;                    % fixed quadrature nodes per segment
P.opt.use_fmincon = true;
P.opt.maxIter   = 60;
P.opt.maxFev    = 600;
P.opt.TolX      = 1e-3;
P.opt.TolFun    = 1e-2;

%% 5. Output Folder Paths (Relative to Repository Root)
this_dir               = fileparts(mfilename('fullpath'));
repo_root              = fileparts(fileparts(this_dir));
P.paths.project_root   = repo_root;
P.paths.img_root       = fullfile(repo_root, 'results', 'trajectory_optimization');
P.paths.img_circle     = fullfile(P.paths.img_root, 'circle');
P.paths.img_lemniscate = fullfile(P.paths.img_root, 'lemniscate');
P.paths.img_line       = fullfile(P.paths.img_root, 'line');
P.paths.ts_dir         = fullfile(this_dir, 'generated_timeseries');
end