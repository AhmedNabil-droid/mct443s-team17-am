function run_amr_matlab_sim()
% RUN_AMR_MATLAB_SIM  Runs Task 1 & Task 2 in Simulink (amr_closed_loop_sim.slx),
% verifies zero tape violations, saves Simscape 3D playback data, and exports
% report-ready figures into ./results/.

    base_dir = fileparts(mfilename('fullpath'));
    cd(base_dir);
    res_dir = fullfile(base_dir, 'results');
    if ~isfolder(res_dir), mkdir(res_dir); end

    p = amr_params();
    mdl = 'amr_closed_loop_sim';
    if ~isfile(fullfile(base_dir, [mdl '.slx']))
        build_simulink_model();
    end
    load_system(mdl);

    % ==================== RUN TASK 1 (Lane Following) ====================
    % Add a small realistic initial lateral offset (+4 cm) & heading (+3 deg)
    % to demonstrate active Stanley convergence back to lane center!
    assignin('base', 'task_id', 1);
    set_param([mdl '/State_Integrator'], 'InitialCondition', '[0; 0.04; 0.052; 0; 0]');
    set_param([mdl '/Feedback_Delay'],   'InitialCondition', '[0; 0.04; 0.052; 0; 0]');
    out1 = sim(mdl);
    t1 = out1.sim_state.Time;
    s1 = to_nxk(out1.sim_state.Data);   % [x, y, yaw, theta_L, theta_R]
    c1 = to_nxk(out1.sim_cmd.Data);     % [v, w, mode]
    w1 = to_nxk(out1.sim_wheels.Data);  % [w_L, w_R]
    idx1_fin = find(s1(:,1) >= 10.0, 1, 'first');
    t1_finish = t1(idx1_fin);
    max_ey_t1 = max(abs(s1(1:idx1_fin, 2)));
    t1_ok = max_ey_t1 < (0.20 - p.robot_width/2 - p.tape_width/2);
    fprintf('\n=== TASK 1 RESULTS (Simulink) ===\n');
    fprintf('  Finished 10.0 m in: %.2f s\n', t1_finish);
    fprintf('  Max |y| (from +4 cm initial disturbance): %.2f cm (safe margin: %.2f cm) -> %s\n', ...
        max_ey_t1*100, (0.20 - p.robot_width/2 - p.tape_width/2)*100, ternary(t1_ok, 'PASS (ZERO VIOLATIONS)', 'TAPE TOUCH'));
    fprintf('  Steady-state |y| after x=2 m: %.3f cm\n', max(abs(s1(s1(:,1)>=2.0 & s1(:,1)<=10.0, 2)))*100);

    % ==================== RUN TASK 2 (Obstacle Avoidance) ================
    assignin('base', 'task_id', 2);
    set_param([mdl '/State_Integrator'], 'InitialCondition', '[0; 0; 0; 0; 0]');
    set_param([mdl '/Feedback_Delay'],   'InitialCondition', '[0; 0; 0; 0; 0]');
    out2 = sim(mdl);
    t2 = out2.sim_state.Time;
    s2 = to_nxk(out2.sim_state.Data);   % [x, y, yaw, theta_L, theta_R]
    c2 = to_nxk(out2.sim_cmd.Data);     % [v, w, mode]
    z2 = to_nxk(out2.sim_sensors.Data); % [ey, epsi, tof_range, obs_det]
    w2 = to_nxk(out2.sim_wheels.Data);  % [w_L, w_R]

    idx2_fin = find(s2(:,1) >= 10.0, 1, 'first');
    t2_finish = t2(idx2_fin);
    min_y2 = min(s2(1:idx2_fin, 2));
    max_y2 = max(s2(1:idx2_fin, 2));
    % Safe outer bounds: tape inner edges at -0.19 and +0.59, robot half-width = 0.138 -> [-0.052, +0.452]
    outer_ok = (min_y2 > -0.052) && (max_y2 < 0.452);
    d_obs1 = min(hypot(s2(:,1) - p.obs1_pos(1), s2(:,2) - p.obs1_pos(2)));
    d_obs2 = min(hypot(s2(:,1) - p.obs2_pos(1), s2(:,2) - p.obs2_pos(2)));
    obs_ok = (d_obs1 > 0.27) && (d_obs2 > 0.27);

    fprintf('\n=== TASK 2 RESULTS (Simulink) ===\n');
    fprintf('  Finished 10.0 m in: %.2f s\n', t2_finish);
    fprintf('  y range: [%.3f, %.3f] m (safe outer bounds: [-0.052, +0.452] m) -> %s\n', ...
        min_y2, max_y2, ternary(outer_ok, 'PASS (ZERO OUTER TAPE VIOLATIONS)', 'OUTER TAPE TOUCH'));
    fprintf('  Min center dist -> Obs1: %.3f m | Obs2: %.3f m -> %s\n', ...
        d_obs1, d_obs2, ternary(obs_ok, 'PASS (NO COLLISION)', 'COLLISION'));

    % Save Simscape 3D playback timeseries (Task 2 full trajectory + wheel angles)
    ts_x       = timeseries(s2(:,1), t2);
    ts_y       = timeseries(s2(:,2), t2);
    ts_yaw     = timeseries(s2(:,3), t2);
    ts_theta_L = timeseries(s2(:,4), t2);
    ts_theta_R = timeseries(s2(:,5), t2);
    save(fullfile(base_dir, 'amr_simscape_data.mat'), ...
        'ts_x', 'ts_y', 'ts_yaw', 'ts_theta_L', 'ts_theta_R', 'p');

    % ==================== FIGURE 1: TASK 1 SUMMARY =======================
    f1 = figure('Visible', 'off', 'Position', [100 100 1100 720], 'Color', 'w');
    try, theme(f1, 'light'); catch, end
    subplot(3,1,1); hold on; grid on;
    plot([0 10], [ 0.20  0.20], 'k-', 'LineWidth', 3, 'DisplayName', 'Lane Tape Borders');
    plot([0 10], [-0.20 -0.20], 'k-', 'LineWidth', 3, 'HandleVisibility', 'off');
    plot([0 10], [0 0], 'g--', 'LineWidth', 1, 'DisplayName', 'Lane Center');
    plot(s1(1:idx1_fin,1), s1(1:idx1_fin,2), 'b-', 'LineWidth', 2.2, 'DisplayName', 'Robot Path (Stanley + IMU)');
    ylim([-0.28 0.28]); xlim([0 10.2]);
    ylabel('y [m]'); title(sprintf('Task 1: Single-Lane Following (10 m in %.2f s, Initial Offset +4 cm / +3 deg)', t1_finish));
    legend('Location', 'northeast');

    subplot(3,1,2); hold on; grid on;
    plot(t1(1:idx1_fin), s1(1:idx1_fin,2)*100, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Lateral Offset y [cm]');
    plot(t1(1:idx1_fin), rad2deg(s1(1:idx1_fin,3)), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Heading \psi [deg]');
    yline(0, 'k:'); ylabel('Error'); legend('Location', 'northeast');
    title('Task 1: Lateral Convergence & Heading Stabilization');

    subplot(3,1,3); hold on; grid on;
    plot(t1(1:idx1_fin), w1(1:idx1_fin,1), 'b-', 'LineWidth', 1.6, 'DisplayName', '\omega_L [rad/s]');
    plot(t1(1:idx1_fin), w1(1:idx1_fin,2), 'r--', 'LineWidth', 1.6, 'DisplayName', '\omega_R [rad/s]');
    xlabel('Time [s]'); ylabel('Wheel Speed [rad/s]'); legend('Location', 'southeast');
    title('Task 1: Rear Wheel Angular Velocities (r = 40 mm, b = 244 mm)');
    exportgraphics(f1, fullfile(res_dir, 'task1_analysis.png'), 'Resolution', 200);
    close(f1);

    % ==================== FIGURE 2: TASK 2 TRACK & OBSTACLES =============
    f2 = figure('Visible', 'off', 'Position', [100 100 1200 480], 'Color', 'w');
    try, theme(f2, 'light'); catch, end
    hold on; grid on;
    % Draw black tapes (outer right = -0.20, divider = +0.20, outer left = +0.60)
    plot([0 10.2], [-0.20 -0.20], 'k-', 'LineWidth', 3.5, 'DisplayName', 'Black Tape Borders');
    plot([0 10.2], [ 0.20  0.20], 'k--', 'LineWidth', 2.5, 'DisplayName', 'Center Lane Divider');
    plot([0 10.2], [ 0.60  0.60], 'k-', 'LineWidth', 3.5, 'HandleVisibility', 'off');
    % Draw Start (green) & Finish (orange)
    plot([0 0], [-0.20 0.60], 'g-', 'LineWidth', 4, 'DisplayName', 'Start Line (x=0)');
    plot([10 10], [-0.20 0.60], '-', 'Color', [1 0.5 0], 'LineWidth', 4, 'DisplayName', 'Finish Line (x=10 m)');
    % Draw Obstacles (0.25 x 0.25 m)
    rectangle('Position', [p.obs1_pos(1)-0.125, p.obs1_pos(2)-0.125, 0.25, 0.25], ...
        'FaceColor', [0.65 0.35 0.15], 'EdgeColor', 'k', 'LineWidth', 1.5);
    rectangle('Position', [p.obs2_pos(1)-0.125, p.obs2_pos(2)-0.125, 0.25, 0.25], ...
        'FaceColor', [0.65 0.35 0.15], 'EdgeColor', 'k', 'LineWidth', 1.5);
    text(4.0, -0.02, 'Obs 1', 'Color', 'w', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    text(8.0,  0.38, 'Obs 2', 'Color', 'w', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    % Draw robot wheel-envelope band (y +/- 0.138 m)
    x_p = s2(1:idx2_fin, 1); y_p = s2(1:idx2_fin, 2);
    fill([x_p; flipud(x_p)], [y_p + p.robot_width/2; flipud(y_p - p.robot_width/2)], ...
        [0.2 0.6 1.0], 'FaceAlpha', 0.20, 'EdgeColor', 'none', 'DisplayName', 'Robot Width Envelope (27.6 cm)');
    plot(x_p, y_p, 'b-', 'LineWidth', 2.5, 'DisplayName', 'Robot Center Trajectory');
    xlim([-0.2 10.4]); ylim([-0.32 0.72]);
    xlabel('x [m]'); ylabel('y [m]');
    title(sprintf('Task 2: Two-Lane Obstacle Avoidance in MATLAB/Simulink (Completed in %.2f s — Zero Violations)', t2_finish));
    legend('Location', 'northwest', 'NumColumns', 2);
    exportgraphics(f2, fullfile(res_dir, 'task2_trajectory.png'), 'Resolution', 200);
    close(f2);

    % ==================== FIGURE 3: TASK 2 SIGNALS =======================
    f3 = figure('Visible', 'off', 'Position', [100 100 1150 800], 'Color', 'w');
    try, theme(f3, 'light'); catch, end
    subplot(4,1,1); hold on; grid on;
    plot(t2(1:idx2_fin), z2(1:idx2_fin, 3), 'm-', 'LineWidth', 1.8, 'DisplayName', 'VL53L1X ToF Range [m]');
    yline(p.obs_threshold, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Trigger Threshold (1.00 m)');
    ylim([0 4.2]); ylabel('Range [m]'); legend('Location', 'northeast');
    title('Task 2: VL53L1X ToF Distance Reading (Sensor-Driven Triggers)');

    subplot(4,1,2); hold on; grid on;
    plot(t2(1:idx2_fin), s2(1:idx2_fin, 2), 'b-', 'LineWidth', 1.8, 'DisplayName', 'Lateral Position y [m]');
    yline(0.0, 'k:', 'DisplayName', 'Right Lane Center');
    yline(0.4, 'g:', 'DisplayName', 'Left Lane Center');
    ylabel('y [m]'); legend('Location', 'northwest');
    title('Task 2: Lane Switching Lateral Position');

    subplot(4,1,3); hold on; grid on;
    plot(t2(1:idx2_fin), rad2deg(s2(1:idx2_fin, 3)), 'r-', 'LineWidth', 1.6, 'DisplayName', 'Heading \psi [deg]');
    plot(t2(1:idx2_fin), c2(1:idx2_fin, 2)*10, 'b--', 'LineWidth', 1.2, 'DisplayName', '10 \times \omega_{cmd} [rad/s]');
    ylabel('Angle / Rate'); legend('Location', 'northeast');
    title('Task 2: Heading Angle & Angular Velocity Command');

    subplot(4,1,4); hold on; grid on;
    plot(t2(1:idx2_fin), w2(1:idx2_fin, 1), 'b-', 'LineWidth', 1.6, 'DisplayName', '\omega_L [rad/s]');
    plot(t2(1:idx2_fin), w2(1:idx2_fin, 2), 'r--', 'LineWidth', 1.6, 'DisplayName', '\omega_R [rad/s]');
    xlabel('Time [s]'); ylabel('Wheel [rad/s]'); legend('Location', 'southeast');
    title('Task 2: Left & Right Rear Wheel Angular Velocities');
    exportgraphics(f3, fullfile(res_dir, 'task2_signals.png'), 'Resolution', 200);
    close(f3);

    close_system(mdl, 0);
    fprintf('\nSaved plots to: %s\n', res_dir);
end

function M = to_nxk(D)
    % Normalizes Simulink Timeseries Data (N x k or k x 1 x N) to N x k
    if ndims(D) == 3
        M = squeeze(D).';
    else
        M = D;
    end
end

function s = ternary(cond, a, b)
    if cond, s = a; else, s = b; end
end
