function build_simulink_model()
% BUILD_SIMULINK_MODEL  Programmatically creates amr_closed_loop_sim.slx
% Complete Simulink block diagram:
%   [Sensors & Perception] -> [Stanley + Task 2 State Machine] -> [Diff-Drive Kinematics] -> [Integrator]
% Runs cleanly for both Task 1 (task_id = 1) and Task 2 (task_id = 2).

    mdl = 'amr_closed_loop_sim';
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    slx_path = fullfile(fileparts(mfilename('fullpath')), [mdl '.slx']);
    if isfile(slx_path)
        delete(slx_path);
    end

    new_system(mdl);
    open_system(mdl);

    % Fixed-step solver (50 Hz)
    set_param(mdl, ...
        'SolverType', 'Fixed-step', ...
        'Solver', 'ode4', ...
        'FixedStep', '0.02', ...
        'StopTime', '26.0');

    % --- 1) Task Selector Constant (1 = Lane Following, 2 = Obstacle Avoidance) ---
    add_block('simulink/Sources/Constant', [mdl '/Task_Mode'], ...
        'Value', 'task_id', 'Position', [40 40 100 70]);

    % --- 2) Sensors & Perception Block (Camera IPM + VL53L1X 27-deg ToF) ---
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Sensors_Perception'], ...
        'Position', [170 110 340 230]);

    % --- 3) Stanley + IMU + Task 2 State Machine Controller ---
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Stanley_Controller'], ...
        'Position', [420 90 610 250]);

    % --- 4) Differential Drive Kinematics Plant ---
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/DiffDrive_Kinematics'], ...
        'Position', [690 105 870 235]);

    % --- 5) State Integrator [x; y; yaw; theta_L; theta_R] ---
    add_block('simulink/Continuous/Integrator', [mdl '/State_Integrator'], ...
        'InitialCondition', '[0; 0; 0; 0; 0]', ...
        'Position', [940 135 980 175]);

    % --- 6) Unit Delay for algebraic-loop-free sensor feedback ---
    add_block('simulink/Discrete/Unit Delay', [mdl '/Feedback_Delay'], ...
        'InitialCondition', '[0; 0; 0; 0; 0]', ...
        'SampleTime', '0.02', ...
        'Position', [520 310 560 350], ...
        'Orientation', 'left');

    % --- 7) Scopes & Workspace Loggers ---
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_State'], ...
        'VariableName', 'sim_state', 'SaveFormat', 'Timeseries', ...
        'Position', [1040 135 1130 165]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_Cmd'], ...
        'VariableName', 'sim_cmd', 'SaveFormat', 'Timeseries', ...
        'Position', [690 25 780 55]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_Sensors'], ...
        'VariableName', 'sim_sensors', 'SaveFormat', 'Timeseries', ...
        'Position', [420 25 520 55]);
    add_block('simulink/Sinks/To Workspace', [mdl '/Log_Wheels'], ...
        'VariableName', 'sim_wheels', 'SaveFormat', 'Timeseries', ...
        'Position', [940 215 1030 245]);

    add_block('simulink/Sinks/Scope', [mdl '/Pose_Scope'], ...
        'Position', [1065 215 1105 250]);

    % --- Populate MATLAB Function Block Scripts ---
    rt = sfroot;
    charts = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Sensors_Perception']);
    charts(1).Script = strjoin({
        'function [ey, epsi, tof_range, obs_det] = Sensors_Perception(state, task_id, target_lane)'
        '% Simulates ESP32-CAM lane error (e_y, e_psi) + VL53L1X 27-deg ToF cone'
        'x   = state(1);'
        'y   = state(2);'
        'yaw = state(3);'
        ''
        '% Active lane center: RIGHT = 0.00 m, LEFT = +0.40 m'
        'if task_id == 1 || target_lane < 0.5'
        '    y_lane = 0.0;'
        'else'
        '    y_lane = 0.40;'
        'end'
        ''
        '% Camera cross-track error (>0 means lane center is to the LEFT) & heading error'
        'ey   = (y_lane - y) * cos(yaw);'
        'epsi = atan2(sin(-yaw), cos(-yaw));'
        ''
        '% VL53L1X 27-deg cone ray-box intersection with Obstacle 1 (4, 0) & Obstacle 2 (8, 0.4)'
        'tof_range = 4.0;'
        'if task_id == 2'
        '    sx = x + 0.235 * cos(yaw);'
        '    sy = y + 0.235 * sin(yaw);'
        '    obstacles = [4.0, 0.0; 8.0, 0.40];'
        '    half_b = 0.125;'
        '    angles = linspace(-0.2356, 0.2356, 9);'
        '    for k = 1:2'
        '        ox = obstacles(k, 1); oy = obstacles(k, 2);'
        '        for j = 1:9'
        '            th = yaw + angles(j);'
        '            dx = cos(th); dy = sin(th);'
        '            % Slab intersection with [ox-half_b, ox+half_b] x [oy-half_b, oy+half_b]'
        '            if abs(dx) < 1e-6, tx1 = -1e9; tx2 = 1e9;'
        '            else, t1 = (ox - half_b - sx)/dx; t2 = (ox + half_b - sx)/dx; tx1 = min(t1,t2); tx2 = max(t1,t2); end'
        '            if abs(dy) < 1e-6, ty1 = -1e9; ty2 = 1e9;'
        '            else, t1 = (oy - half_b - sy)/dy; t2 = (oy + half_b - sy)/dy; ty1 = min(t1,t2); ty2 = max(t1,t2); end'
        '            tmin = max(tx1, ty1); tmax = min(tx2, ty2);'
        '            if tmax >= max(tmin, 0.04) && tmin >= 0.04 && tmin < tof_range'
        '                tof_range = tmin;'
        '            end'
        '        end'
        '    end'
        'end'
        'obs_det = double(tof_range <= 1.00);'
        'end'
    }, newline);

    charts2 = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Stanley_Controller']);
    charts2(1).Script = strjoin({
        'function [v_cmd, w_cmd, target_lane, mode_id] = Stanley_Controller(state, ey, epsi, obs_det, task_id)'
        '% Stanley + IMU-damped lane following + Task 2 S-curve lane-switching state machine'
        'persistent fsm_state y_target last_switch_steps step_count prev_w'
        'if isempty(fsm_state)'
        '    fsm_state = 1;          % 1=FOLLOW_R, 2=SW_L, 3=FOLLOW_L, 4=SW_R, 5=FOLLOW_FINAL, 6=FINISHED'
        '    y_target  = 0.0;'
        '    last_switch_steps = -1000;'
        '    step_count = 0;'
        '    prev_w = 0.0;'
        'end'
        'step_count = step_count + 1;'
        ''
        'x   = state(1);'
        'y   = state(2);'
        'yaw = state(3);'
        ''
        'v_cruise = 0.55; v_switch = 0.38;'
        'k_stanley = 1.6; k_heading = 1.4; k_yaw_rate = 0.12; max_w = 1.8;'
        'k_lat_sw = 1.6; k_yaw_sw = 2.2; max_sw_yaw = 0.45;'
        'cooldown_ok = (step_count - last_switch_steps) >= 75; % 1.5 s at 50 Hz'
        ''
        'if x >= 10.20'
        '    fsm_state = 6;'
        'end'
        ''
        'if fsm_state == 6'
        '    v_cmd = 0.0; w_cmd = 0.0; target_lane = 0.0; mode_id = 6.0; prev_w = 0.0;'
        '    return;'
        'end'
        ''
        'if task_id == 1'
        '    v_eff = max(v_cruise, 0.20);'
        '    w_raw = k_heading * epsi + atan2(k_stanley * ey, v_eff) - k_yaw_rate * prev_w;'
        '    v_cmd = v_cruise;'
        '    w_cmd = max(-max_w, min(max_w, w_raw));'
        '    target_lane = 0.0; mode_id = 1.0; prev_w = w_cmd;'
        '    return;'
        'end'
        ''
        '% Task 2 State Machine'
        'if fsm_state == 1 && obs_det > 0.5 && cooldown_ok'
        '    y_target = y + 0.40;'
        '    fsm_state = 2;'
        'elseif fsm_state == 2'
        '    if abs(y_target - y) < 0.035 && abs(yaw) < 0.06'
        '        fsm_state = 3;'
        '        last_switch_steps = step_count;'
        '    end'
        'elseif fsm_state == 3 && obs_det > 0.5 && cooldown_ok'
        '    y_target = y - 0.40;'
        '    fsm_state = 4;'
        'elseif fsm_state == 4'
        '    if abs(y_target - y) < 0.035 && abs(yaw) < 0.06'
        '        fsm_state = 5;'
        '        last_switch_steps = step_count;'
        '    end'
        'end'
        ''
        'if fsm_state == 2 || fsm_state == 4'
        '    dy = y_target - y;'
        '    yaw_des = max(-max_sw_yaw, min(max_sw_yaw, k_lat_sw * dy));'
        '    yaw_err = atan2(sin(yaw_des - yaw), cos(yaw_des - yaw));'
        '    w_raw = k_yaw_sw * yaw_err - k_yaw_rate * prev_w;'
        '    v_cmd = v_switch;'
        'else'
        '    v_eff = max(v_cruise, 0.20);'
        '    w_raw = k_heading * epsi + atan2(k_stanley * ey, v_eff) - k_yaw_rate * prev_w;'
        '    if abs(ey) > 0.06 || abs(epsi) > 0.15'
        '        v_cmd = v_switch;'
        '    else'
        '        v_cmd = v_cruise;'
        '    end'
        'end'
        ''
        'w_cmd = max(-max_w, min(max_w, w_raw));'
        'target_lane = double(fsm_state == 2 || fsm_state == 3);'
        'mode_id = double(fsm_state);'
        'prev_w = w_cmd;'
        'end'
    }, newline);

    charts3 = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/DiffDrive_Kinematics']);
    charts3(1).Script = strjoin({
        'function [dstate, w_wheels] = DiffDrive_Kinematics(v, w, state)'
        '% Differential-Drive kinematics: r = 0.040 m (80 mm dia), b = 0.244 m'
        'r = 0.040;'
        'b = 0.244;'
        'yaw = state(3);'
        ''
        'xdot   = v * cos(yaw);'
        'ydot   = v * sin(yaw);'
        'yawdot = w;'
        'w_L    = (v - 0.5 * b * w) / r;'
        'w_R    = (v + 0.5 * b * w) / r;'
        ''
        'dstate   = [xdot; ydot; yawdot; w_L; w_R];'
        'w_wheels = [w_L; w_R];'
        'end'
    }, newline);

    % --- Muxes for logging ---
    add_block('simulink/Signal Routing/Mux', [mdl '/Cmd_Mux'], ...
        'Inputs', '3', 'Position', [645 20 650 60]);
    add_block('simulink/Signal Routing/Mux', [mdl '/Sensor_Mux'], ...
        'Inputs', '4', 'Position', [380 20 385 60]);
    add_block('simulink/Discrete/Unit Delay', [mdl '/Lane_Hint_Delay'], ...
        'InitialCondition', '0', 'SampleTime', '0.02', ...
        'Position', [365 265 405 295], 'Orientation', 'left');

    % --- Connect All Signals ---
    % Feedback state -> Sensors, Controller, Kinematics
    add_line(mdl, 'State_Integrator/1', 'Log_State/1', 'autorouting', 'on');
    add_line(mdl, 'State_Integrator/1', 'Pose_Scope/1', 'autorouting', 'on');
    add_line(mdl, 'State_Integrator/1', 'Feedback_Delay/1', 'autorouting', 'on');
    add_line(mdl, 'Feedback_Delay/1', 'Sensors_Perception/1', 'autorouting', 'on');
    add_line(mdl, 'Feedback_Delay/1', 'Stanley_Controller/1', 'autorouting', 'on');
    add_line(mdl, 'Feedback_Delay/1', 'DiffDrive_Kinematics/3', 'autorouting', 'on');

    % Task Mode -> Sensors & Controller
    add_line(mdl, 'Task_Mode/1', 'Sensors_Perception/2', 'autorouting', 'on');
    add_line(mdl, 'Task_Mode/1', 'Stanley_Controller/5', 'autorouting', 'on');

    % Lane hint feedback
    add_line(mdl, 'Stanley_Controller/3', 'Lane_Hint_Delay/1', 'autorouting', 'on');
    add_line(mdl, 'Lane_Hint_Delay/1', 'Sensors_Perception/3', 'autorouting', 'on');

    % Sensors -> Controller & Logger
    add_line(mdl, 'Sensors_Perception/1', 'Stanley_Controller/2', 'autorouting', 'on');
    add_line(mdl, 'Sensors_Perception/2', 'Stanley_Controller/3', 'autorouting', 'on');
    add_line(mdl, 'Sensors_Perception/4', 'Stanley_Controller/4', 'autorouting', 'on');
    add_line(mdl, 'Sensors_Perception/1', 'Sensor_Mux/1', 'autorouting', 'on');
    add_line(mdl, 'Sensors_Perception/2', 'Sensor_Mux/2', 'autorouting', 'on');
    add_line(mdl, 'Sensors_Perception/3', 'Sensor_Mux/3', 'autorouting', 'on');
    add_line(mdl, 'Sensors_Perception/4', 'Sensor_Mux/4', 'autorouting', 'on');
    add_line(mdl, 'Sensor_Mux/1', 'Log_Sensors/1', 'autorouting', 'on');

    % Controller -> Kinematics & Logger
    add_line(mdl, 'Stanley_Controller/1', 'DiffDrive_Kinematics/1', 'autorouting', 'on');
    add_line(mdl, 'Stanley_Controller/2', 'DiffDrive_Kinematics/2', 'autorouting', 'on');
    add_line(mdl, 'Stanley_Controller/1', 'Cmd_Mux/1', 'autorouting', 'on');
    add_line(mdl, 'Stanley_Controller/2', 'Cmd_Mux/2', 'autorouting', 'on');
    add_line(mdl, 'Stanley_Controller/4', 'Cmd_Mux/3', 'autorouting', 'on');
    add_line(mdl, 'Cmd_Mux/1', 'Log_Cmd/1', 'autorouting', 'on');

    % Kinematics -> Integrator & Wheel Logger
    add_line(mdl, 'DiffDrive_Kinematics/1', 'State_Integrator/1', 'autorouting', 'on');
    add_line(mdl, 'DiffDrive_Kinematics/2', 'Log_Wheels/1', 'autorouting', 'on');

    save_system(mdl, slx_path);
    fprintf('Built and saved Simulink model: %s\n', slx_path);
end
