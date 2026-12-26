function p = amr_params()
% AMR_PARAMS  Single source of truth for MCT443s Team 17 AMR (MATLAB/Simulink)
% Matches ROS 2 amr_robot.urdf.xacro, track.sdf, amr_perception, and amr_control.

    % --- Robot Geometry (Final Dimensions) ---
    p.wheel_radius     = 0.040;    % [m] 80 mm diameter rear drive wheels
    p.wheel_separation = 0.244;    % [m] distance between rear wheel centers
    p.robot_width      = 0.276;    % [m] outer tire-to-tire width (<= 0.30 m)
    p.robot_length     = 0.3366;   % [m] 250 mm rect + 86.6 mm tapered nose
    p.tof_x_offset     = 0.235;    % [m] ToF sensor ahead of rear wheel axle

    % --- Track Geometry (Local frame: right lane center y = 0, left lane y = +0.40) ---
    p.track_length     = 10.20;    % [m] finish line at 10.0 m (+0.20 m clearance)
    p.lane_width       = 0.40;     % [m]
    p.tape_width       = 0.02;     % [m]

    % --- Task 2 Obstacles (0.25 x 0.25 x 0.25 m boxes) ---
    p.obs1_pos         = [4.0, 0.00];   % right lane at x = 4 m
    p.obs2_pos         = [8.0, 0.40];   % left  lane at x = 8 m
    p.obs_size         = 0.25;          % [m] cube side length

    % --- Sensor Parameters (VL53L1X ToF + Camera + IMU) ---
    p.tof_min_range    = 0.04;          % [m]
    p.tof_max_range    = 4.00;          % [m]
    p.tof_fov_rad      = deg2rad(27.0); % 27 deg cone (+/- 13.5 deg)
    p.tof_num_rays     = 9;
    p.obs_threshold    = 1.00;          % [m] obstacle trigger distance

    % --- Stanley + IMU-Damped + S-Curve Controller Gains (match amr_control) ---
    p.target_speed     = 0.55;     % [m/s]
    p.switch_speed     = 0.38;     % [m/s]
    p.k_stanley        = 1.6;
    p.k_heading        = 1.4;
    p.k_yaw_rate       = 0.12;
    p.max_angular      = 1.8;      % [rad/s]
    p.k_lat_switch     = 1.6;
    p.k_yaw_switch     = 2.2;
    p.max_switch_yaw   = 0.45;     % [rad] (~25.8 deg)
    p.switch_cooldown  = 1.5;      % [s]

    % --- Simulation Timing ---
    p.dt               = 0.02;     % [s] 50 Hz fixed step
    p.t_stop           = 26.0;     % [s]
end
