function build_simscape_model()
% BUILD_SIMSCAPE_MODEL  Clean, modular Simscape Multibody 3D model (amr_simscape_robot.slx).
% Top-level layout (only 4 logical blocks + Simscape setup):
%   1) Track_And_Obstacles  : 10 m two-lane black tape track, start/finish, Obstacle 1 & 2
%   2) Trajectory_Inputs    : Task 2 closed-loop trajectory (x, y, yaw, theta_L, theta_R)
%   3) Planar_Joint         : Moves the robot in the ground plane (X, Y, Yaw)
%   4) AMR_Robot            : Real Inventor CAD shell + lumped inertia + 2 spinning rear wheels

    base_dir = fileparts(mfilename('fullpath'));
    cd(base_dir);
    if ~isfile(fullfile(base_dir, 'amr_simscape_data.mat'))
        run_amr_matlab_sim();
    end

    mdl = 'amr_simscape_robot';
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    slx_path = fullfile(base_dir, [mdl '.slx']);
    if isfile(slx_path), delete(slx_path); end

    new_system(mdl);
    load_system(mdl);
    set_param(mdl, 'SolverType', 'Variable-step', 'Solver', 'ode23t', ...
        'StopTime', '22.0', 'PreLoadFcn', "load('amr_simscape_data.mat');");
    evalin('base', "load('amr_simscape_data.mat');");

    % ==================== 1) WORLD & SOLVER SETUP ====================
    add_block('sm_lib/Frames and Transforms/World Frame', [mdl '/World'], 'Position', [40 160 80 200]);
    add_block('sm_lib/Utilities/Mechanism Configuration', [mdl '/MechConfig'], 'Position', [40 245 85 285]);
    add_block('nesl_utility/Solver Configuration', [mdl '/SolverConfig'], 'Position', [40 320 85 355]);
    w_ph  = get_param([mdl '/World'], 'PortHandles');
    mc_ph = get_param([mdl '/MechConfig'], 'PortHandles');
    sc_ph = get_param([mdl '/SolverConfig'], 'PortHandles');
    add_line(mdl, w_ph.RConn(1), mc_ph.RConn(1), 'autorouting', 'on');
    add_line(mdl, w_ph.RConn(1), sc_ph.RConn(1), 'autorouting', 'on');

    % ==================== 2) SUBSYSTEM: TRACK & OBSTACLES ============
    trk = [mdl '/Track_And_Obstacles'];
    add_block('built-in/Subsystem', trk, 'Position', [200 280 350 350]);
    add_block('nesl_utility/Connection Port', [trk '/W'], 'Side', 'Left', 'Position', [20 200 50 220]);
    tw_ph = get_param([trk '/W'], 'PortHandles');
    add_brick(trk, tw_ph.RConn(1), 'Track_Floor', [12.0 2.4 0.02],  [5.0  0.20 -0.01],  [0.86 0.86 0.86], [140  30]);
    add_brick(trk, tw_ph.RConn(1), 'Tape_Right',  [10.0 0.02 0.002],[5.0 -0.20  0.001], [0.05 0.05 0.05], [140  95]);
    add_brick(trk, tw_ph.RConn(1), 'Tape_Center', [10.0 0.02 0.002],[5.0  0.20  0.001], [0.05 0.05 0.05], [140 160]);
    add_brick(trk, tw_ph.RConn(1), 'Tape_Left',   [10.0 0.02 0.002],[5.0  0.60  0.001], [0.05 0.05 0.05], [140 225]);
    add_brick(trk, tw_ph.RConn(1), 'Start_Line',  [0.05 0.78 0.003],[0.0  0.20  0.0015],[0.00 0.80 0.15], [140 290]);
    add_brick(trk, tw_ph.RConn(1), 'Finish_Line', [0.05 0.78 0.003],[10.0 0.20  0.0015],[1.00 0.50 0.00], [140 355]);
    add_brick(trk, tw_ph.RConn(1), 'Obstacle_1',  [0.25 0.25 0.25], [4.0  0.00  0.125], [0.65 0.35 0.15], [140 420]);
    add_brick(trk, tw_ph.RConn(1), 'Obstacle_2',  [0.25 0.25 0.25], [8.0  0.40  0.125], [0.65 0.35 0.15], [140 485]);
    trk_ph = get_param(trk, 'PortHandles');
    add_line(mdl, w_ph.RConn(1), trk_ph.LConn(1), 'autorouting', 'on');

    % ==================== 3) SUBSYSTEM: TRAJECTORY INPUTS ============
    inp = [mdl '/Trajectory_Inputs'];
    add_block('built-in/Subsystem', inp, 'Position', [40 20 175 130]);
    add_motion_out(inp, 'X_Pos',   'ts_x',       'm',   '1', [30  30]);
    add_motion_out(inp, 'Y_Pos',   'ts_y',       'm',   '2', [30 100]);
    add_motion_out(inp, 'Yaw',     'ts_yaw',     'rad', '3', [30 170]);
    add_motion_out(inp, 'Theta_L', 'ts_theta_L', 'rad', '4', [30 240]);
    add_motion_out(inp, 'Theta_R', 'ts_theta_R', 'rad', '5', [30 310]);
    inp_ph = get_param(inp, 'PortHandles');

    % ==================== 4) PLANAR JOINT (World -> Robot) ===========
    pj = [mdl '/Planar_Joint'];
    add_block('sm_lib/Joints/Planar Joint', pj, 'Position', [240 120 315 215]);
    set_param(pj, ...
        'PxTorqueActuationMode', 'ComputedTorque', 'PxMotionActuationMode', 'InputMotion', ...
        'PyTorqueActuationMode', 'ComputedTorque', 'PyMotionActuationMode', 'InputMotion', ...
        'RzTorqueActuationMode', 'ComputedTorque', 'RzMotionActuationMode', 'InputMotion');
    pj_ph = get_param(pj, 'PortHandles');
    add_line(mdl, w_ph.RConn(1),   pj_ph.LConn(1), 'autorouting', 'on');
    add_line(mdl, inp_ph.RConn(1), pj_ph.LConn(2), 'autorouting', 'on');
    add_line(mdl, inp_ph.RConn(2), pj_ph.LConn(3), 'autorouting', 'on');
    add_line(mdl, inp_ph.RConn(3), pj_ph.LConn(4), 'autorouting', 'on');

    % ==================== 5) SUBSYSTEM: AMR ROBOT ====================
    rob = [mdl '/AMR_Robot'];
    add_block('built-in/Subsystem', rob, 'Position', [410 110 560 230]);
    add_block('nesl_utility/Connection Port', [rob '/Base'],   'Side', 'Left', 'Port', '1', 'Position', [20 140 50 160]);
    add_block('nesl_utility/Connection Port', [rob '/q_Left'], 'Side', 'Left', 'Port', '2', 'Position', [20 260 50 280]);
    add_block('nesl_utility/Connection Port', [rob '/q_Right'],'Side', 'Left', 'Port', '3', 'Position', [20 380 50 400]);
    rb_base = get_param([rob '/Base'],   'PortHandles');
    rb_ql   = get_param([rob '/q_Left'], 'PortHandles');
    rb_qr   = get_param([rob '/q_Right'],'PortHandles');

    % Lift from ground (z=0) up to rear wheel axle (z = wheel_radius = 0.040 m)
    add_block('sm_lib/Frames and Transforms/Rigid Transform', [rob '/Axle_Height_TF'], ...
        'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', '[0 0 0.040]', ...
        'Position', [100 132 150 168]);
    ah_ph = get_param([rob '/Axle_Height_TF'], 'PortHandles');
    add_line(rob, rb_base.RConn(1), ah_ph.LConn(1), 'autorouting', 'on');

    % Nested Subsystem: CAD_Chassis_Shell (11 STEP parts + 2.0 kg CoG inertia)
    sh = [rob '/CAD_Chassis_Shell'];
    add_block('built-in/Subsystem', sh, 'Position', [240 60 390 130]);
    add_block('nesl_utility/Connection Port', [sh '/Axle'], 'Side', 'Left', 'Position', [20 260 50 280]);
    sh_ax = get_param([sh '/Axle'], 'PortHandles');
    add_block('sm_lib/Frames and Transforms/Rigid Transform', [sh '/CoG_TF'], ...
        'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', '[0.050 0 0.040]', ...
        'Position', [130 20 175 55]);
    add_block('sm_lib/Body Elements/Inertia', [sh '/Chassis_Inertia'], ...
        'Mass', '2.0', 'MomentsOfInertia', '[0.010 0.015 0.020]', ...
        'Position', [220 20 270 55]);
    cg_ph = get_param([sh '/CoG_TF'], 'PortHandles');
    ci_ph = get_param([sh '/Chassis_Inertia'], 'PortHandles');
    ci_port = [ci_ph.LConn ci_ph.RConn];
    add_line(sh, sh_ax.RConn(1), cg_ph.LConn(1), 'autorouting', 'on');
    add_line(sh, cg_ph.RConn(1), ci_port(1), 'autorouting', 'on');
    add_cad_part(sh, sh_ax.RConn(1), 'Car_Base_1', 'cad_shell/Car_Base.stp', [0.05000 0.00000 0.01450], [-1.000000 0.000000 0.000000; 0.000000 0.000000 1.000000; 0.000000 1.000000 0.000000], [0.72 0.45 0.28], [130 80]);
    add_cad_part(sh, sh_ax.RConn(1), 'Car_Back_1', 'cad_shell/Car_Back.stp', [-0.04850 -0.00000 0.04250], [-1.000000 0.000000 0.000000; -0.000000 0.000000 -1.000000; -0.000000 -1.000000 -0.000000], [0.72 0.45 0.28], [130 132]);
    add_cad_part(sh, sh_ax.RConn(1), 'Car_Front_1', 'cad_shell/Car_Front.stp', [0.21921 0.00000 0.04250], [1.000000 -0.000000 -0.000000; 0.000000 -0.000000 1.000000; -0.000000 -1.000000 0.000000], [0.72 0.45 0.28], [130 184]);
    add_cad_part(sh, sh_ax.RConn(1), 'Car_Sides_1', 'cad_shell/Car_Sides.stp', [0.05000 0.09850 0.04250], [0.000000 0.000000 -1.000000; -1.000000 0.000000 -0.000000; 0.000000 1.000000 0.000000], [0.72 0.45 0.28], [130 236]);
    add_cad_part(sh, sh_ax.RConn(1), 'Car_Sides_2', 'cad_shell/Car_Sides.stp', [0.05000 -0.09850 0.04250], [0.000000 0.000000 -1.000000; -1.000000 0.000000 -0.000000; 0.000000 1.000000 0.000000], [0.72 0.45 0.28], [130 288]);
    add_cad_part(sh, sh_ax.RConn(1), 'Alt_Side_2', 'cad_shell/Alt_Side.stp', [0.18429 -0.06358 0.04250], [0.707107 -0.000000 -0.707107; -0.707107 0.000000 -0.707107; 0.000000 1.000000 -0.000000], [0.72 0.45 0.28], [130 340]);
    add_cad_part(sh, sh_ax.RConn(1), 'Alt_Side_3', 'cad_shell/Alt_Side.stp', [0.18435 0.06353 0.04250], [-0.707107 0.000000 -0.707107; -0.707107 0.000000 0.707107; 0.000000 1.000000 0.000000], [0.72 0.45 0.28], [130 392]);
    add_cad_part(sh, sh_ax.RConn(1), 'CAR_TOP_1', 'cad_shell/CAR_TOP.stp', [0.05000 0.00000 0.06250], [0.000000 -0.000000 -1.000000; -1.000000 -0.000000 -0.000000; -0.000000 1.000000 -0.000000], [0.76 0.49 0.31], [130 444]);
    add_cad_part(sh, sh_ax.RConn(1), 'ball_step_1', 'cad_shell/ball_step.stp', [0.15571 -0.00000 -0.00930], [-1.000000 0.000000 -0.000000; -0.000000 0.000000 1.000000; 0.000000 1.000000 0.000000], [0.45 0.20 0.55], [130 496]);
    add_cad_part(sh, sh_ax.RConn(1), 'Flange_Mount_Ball_Transfer_1', 'cad_shell/Ball_Transfer.stp', [0.15571 0.00000 -0.01006], [-1.000000 0.000000 -0.000000; -0.000000 0.000000 1.000000; 0.000000 1.000000 0.000000], [0.90 0.90 0.92], [130 548]);
    add_cad_part(sh, sh_ax.RConn(1), 'TOF_ASSEMBLY_1', 'cad_shell/TOF_ASSEMBLY.stp', [0.22721 0.00000 0.05050], [-0.000000 -0.000000 1.000000; 1.000000 -0.000000 0.000000; 0.000000 1.000000 0.000000], [0.95 0.95 0.95], [130 600]);
    sh_ph = get_param(sh, 'PortHandles');
    add_line(rob, ah_ph.RConn(1), sh_ph.LConn(1), 'autorouting', 'on');

    % Left & Right Rear Drive Wheels (exact CAD track +/-128.9 mm, dia 80 mm)
    add_drive_wheel(rob, ah_ph.RConn(1), rb_ql.RConn(1), 'Left_Wheel',  +0.1289, [240 200]);
    add_drive_wheel(rob, ah_ph.RConn(1), rb_qr.RConn(1), 'Right_Wheel', -0.1289, [240 340]);

    % Connect Planar Joint & Wheel Motion Inputs -> AMR_Robot
    rob_ph = get_param(rob, 'PortHandles');
    add_line(mdl, pj_ph.RConn(1),  rob_ph.LConn(1), 'autorouting', 'on');
    add_line(mdl, inp_ph.RConn(4), rob_ph.LConn(2), 'autorouting', 'on');
    add_line(mdl, inp_ph.RConn(5), rob_ph.LConn(3), 'autorouting', 'on');

    % Auto-arrange every subsystem cleanly
    try
        Simulink.BlockDiagram.arrangeSystem(mdl);
        Simulink.BlockDiagram.arrangeSystem(rob);
        Simulink.BlockDiagram.arrangeSystem(trk);
        Simulink.BlockDiagram.arrangeSystem(inp);
        Simulink.BlockDiagram.arrangeSystem(sh);
    catch
    end

    save_system(mdl, slx_path);
    fprintf('Built organized Subsystem Simscape 3D model: %s\n', slx_path);
    sim(mdl, 'StopTime', '22.0');
    fprintf('Organized Simscape Multibody 3D simulation PASSED (0..22 s, ZERO errors)!\n');
    close_system(mdl, 0);
end

function add_motion_out(sub, name, varname, unit_str, port_num, xy)
    fw = [sub '/' name];
    cv = [sub '/' name '_Conv'];
    cp = [sub '/' name '_Out'];
    add_block('simulink/Sources/From Workspace', fw, 'VariableName', varname, ...
        'Position', [xy(1), xy(2), xy(1)+80, xy(2)+30]);
    add_block('nesl_utility/Simulink-PS Converter', cv, 'Unit', unit_str, ...
        'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', 'InputFilterTimeConstant', '0.02', ...
        'Position', [xy(1)+115, xy(2), xy(1)+150, xy(2)+30]);
    add_block('nesl_utility/Connection Port', cp, 'Side', 'Right', 'Port', port_num, ...
        'Position', [xy(1)+190, xy(2)+5, xy(1)+220, xy(2)+25]);
    add_line(sub, [name '/1'], [name '_Conv/1'], 'autorouting', 'on');
    cv_ph = get_param(cv, 'PortHandles');
    cp_ph = get_param(cp, 'PortHandles');
    add_line(sub, cv_ph.RConn(1), cp_ph.RConn(1), 'autorouting', 'on');
end

function add_cad_part(sub, parent_port, name, step_rel, pos_m, Rmat, rgb, xy)
    tf = [sub '/' name '_TF'];
    fs = [sub '/' name];
    add_block('sm_lib/Frames and Transforms/Rigid Transform', tf, ...
        'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', sprintf('[%.5f %.5f %.5f]', pos_m(1), pos_m(2), pos_m(3)), ...
        'RotationMethod', 'RotationMatrix', 'RotationMatrix', mat2str(Rmat, 6), ...
        'Position', [xy(1), xy(2), xy(1)+45, xy(2)+35]);
    add_block('sm_lib/Body Elements/File Solid', fs, ...
        'ExtGeomFileName', step_rel, 'InertiaType', 'PointMass', 'Mass', '0.01', ...
        'GraphicDiffuseColor', sprintf('[%.2f %.2f %.2f]', rgb(1), rgb(2), rgb(3)), ...
        'Position', [xy(1)+85, xy(2), xy(1)+150, xy(2)+35]);
    tf_ph = get_param(tf, 'PortHandles');
    fs_ph = get_param(fs, 'PortHandles');
    fs_port = [fs_ph.LConn fs_ph.RConn];
    add_line(sub, parent_port, tf_ph.LConn(1), 'autorouting', 'on');
    add_line(sub, tf_ph.RConn(1), fs_port(1), 'autorouting', 'on');
end

function add_drive_wheel(sub, axle_port, q_port, name, y_pos, xy)
    tf = [sub '/' name '_TF'];
    jn = [sub '/' name '_Joint'];
    cy = [sub '/' name '_Tire'];
    hb = [sub '/' name '_Hub'];
    add_block('sm_lib/Frames and Transforms/Rigid Transform', tf, ...
        'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', sprintf('[0 %.4f 0]', y_pos), ...
        'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+X', 'RotationAngle', '-90', ...
        'Position', [xy(1), xy(2), xy(1)+45, xy(2)+35]);
    add_block('sm_lib/Joints/Revolute Joint', jn, ...
        'TorqueActuationMode', 'ComputedTorque', 'MotionActuationMode', 'InputMotion', ...
        'Position', [xy(1)+90, xy(2), xy(1)+140, xy(2)+45]);
    add_block('sm_lib/Body Elements/Cylindrical Solid', cy, ...
        'CylinderRadius', '0.040', 'CylinderLength', '0.032', ...
        'InertiaType', 'Custom', 'Mass', '0.18', 'MomentsOfInertia', '[0.0001 0.0001 0.00015]', ...
        'GraphicDiffuseColor', '[0.15 0.15 0.15]', ...
        'Position', [xy(1)+185, xy(2), xy(1)+235, xy(2)+35]);
    add_block('sm_lib/Body Elements/Cylindrical Solid', hb, ...
        'CylinderRadius', '0.024', 'CylinderLength', '0.034', ...
        'InertiaType', 'PointMass', 'Mass', '0.01', ...
        'GraphicDiffuseColor', '[0.10 0.30 0.85]', ...
        'Position', [xy(1)+185, xy(2)+50, xy(1)+235, xy(2)+85]);
    tf_ph = get_param(tf, 'PortHandles');
    jn_ph = get_param(jn, 'PortHandles');
    cy_ph = get_param(cy, 'PortHandles');
    hb_ph = get_param(hb, 'PortHandles');
    add_line(sub, axle_port, tf_ph.LConn(1), 'autorouting', 'on');
    add_line(sub, tf_ph.RConn(1), jn_ph.LConn(1), 'autorouting', 'on');
    add_line(sub, q_port, jn_ph.LConn(2), 'autorouting', 'on');
    add_line(sub, jn_ph.RConn(1), cy_ph.RConn(1), 'autorouting', 'on');
    add_line(sub, jn_ph.RConn(1), hb_ph.RConn(1), 'autorouting', 'on');
end

function add_brick(sub, parent_port, name, dims, pos, rgb, xy)
    tf = [sub '/' name '_TF'];
    bx = [sub '/' name];
    add_block('sm_lib/Frames and Transforms/Rigid Transform', tf, ...
        'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', sprintf('[%.4f %.4f %.4f]', pos(1), pos(2), pos(3)), ...
        'Position', [xy(1), xy(2), xy(1)+45, xy(2)+35]);
    add_block('sm_lib/Body Elements/Brick Solid', bx, ...
        'BrickDimensions', sprintf('[%.4f %.4f %.4f]', dims(1), dims(2), dims(3)), ...
        'GraphicDiffuseColor', sprintf('[%.2f %.2f %.2f]', rgb(1), rgb(2), rgb(3)), ...
        'Position', [xy(1)+85, xy(2), xy(1)+140, xy(2)+35]);
    tf_ph = get_param(tf, 'PortHandles');
    bx_ph = get_param(bx, 'PortHandles');
    add_line(sub, parent_port, tf_ph.LConn(1), 'autorouting', 'on');
    add_line(sub, tf_ph.RConn(1), bx_ph.RConn(1), 'autorouting', 'on');
end
