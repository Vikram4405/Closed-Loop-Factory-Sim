% create_conveyor_sorter_simulink.m
% Builds a clean, FLAT-CANVAS (NO SUBSYSTEMS) Closed-Loop Factory Conveyor Belt
% Vision Inspection & Physical Simscape Mechatronic Sorter Model:
%   'conveyor_sorter_sim.slx'
%
% Physical & Signal Domains on the Flat Canvas:
%   1. Top-Left (Simulink Controls):
%        - 4 Conveyor Operating Modes (Auto Mixed Stream / Good Parts / Defect Parts / Foreign Bolt)
%          with interactive Manual Switches (double-click live while running!)
%        - Safety E-Stop Reset Switch (Auto-Clear 1.3s vs Hard Safety Latch)
%   2. Center-Left (Closed-Loop Vision & Edge Impulse FOMO + Linear Tracking):
%        - Conveyor_Overhead_Camera (96x96 RGB @ 15 FPS, coupled to physical Simscape Belt Speed!)
%        - EI_Model (Unified Plugin 2 block: 9216-px single-frame FOMO + Linear Tracking + Live Camera HUD)
%        - Closed_Loop_PLC_Controller (Arbitrates Pass Gate / Pneumatic Diverter #1 / Safety E-Stop)
%   3. Top-Right (Simscape Electrical + Rotational Mechanical Conveyor Drive):
%        - 24 V Controlled Supply, Current Sensor, Armature R-L (1.6 Ohm, 5 mH),
%          DC Electromechanical Motor (K = 2.0 N*m/A), Roller Inertia (0.35 kg*m^2),
%          Belt Viscous Load (0.50 N*m/(rad/s)), Motion Sensor -> Belt_Speed_mps (0.85 m/s)
%   4. Bottom-Right (Simscape Translational Pneumatic Diverter Cylinder #1 + Scopes):
%        - Solenoid Force Source (0 / 45 N), Piston Mass (0.65 kg), Return Spring (375 N/m -> 120 mm),
%          Pneumatic Cushion Damper (32 N/(m/s)), Motion Sensor -> Diverter_Stroke_mm (0..120 mm)

fprintf('=== Creating Flat-Canvas Physical Simscape Conveyor Vision Sorter Model ===\n');

baseDir = fileparts(mfilename('fullpath'));
if isempty(baseDir)
    baseDir = pwd;
end
addpath(baseDir);
tbxDir = fullfile(fileparts(baseDir), 'toolbox');
addpath(tbxDir);

load_system('simulink');
load_system('fl_lib');
load_system('nesl_utility');
if exist(fullfile(tbxDir, 'EdgeImpulse_Library.slx'), 'file') == 4
    load_system('EdgeImpulse_Library');
end

modelName = 'conveyor_sorter_sim';
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
new_system(modelName);

% Simscape stiff solver, max step 0.02s for crisp 15 FPS camera & cylinder dynamics
set_param(modelName, 'SolverType', 'Variable-step');
set_param(modelName, 'Solver', 'ode23t');
set_param(modelName, 'MaxStep', '0.02');
set_param(modelName, 'StopTime', '16.0');

% =========================================================================
% 1. TOP-LEFT: INTERACTIVE CONVEYOR PART INJECTION & E-STOP SWITCHES
% =========================================================================
add_block('simulink/Sources/Constant', [modelName '/Mode_0_Auto_Mixed_Belt'], ...
    'Value', '0', 'Position', [30, 40, 145, 70]);

add_block('simulink/Sources/Constant', [modelName '/Mode_1_Good_Parts'], ...
    'Value', '1', 'Position', [30, 95, 145, 125]);

add_block('simulink/Sources/Constant', [modelName '/Mode_2_Defect_Parts'], ...
    'Value', '2', 'Position', [30, 150, 145, 180]);

add_block('simulink/Sources/Constant', [modelName '/Mode_3_Foreign_Bolt'], ...
    'Value', '3', 'Position', [30, 205, 145, 235]);

add_block('simulink/Signal Routing/Manual Switch', [modelName '/Switch_Defect_vs_Foreign'], ...
    'Position', [190, 165, 230, 215], 'sw', '1');
add_line(modelName, 'Mode_2_Defect_Parts/1', 'Switch_Defect_vs_Foreign/1');
add_line(modelName, 'Mode_3_Foreign_Bolt/1', 'Switch_Defect_vs_Foreign/2');

add_block('simulink/Signal Routing/Manual Switch', [modelName '/Switch_Good_vs_Faults'], ...
    'Position', [260, 110, 300, 160], 'sw', '1');
add_line(modelName, 'Mode_1_Good_Parts/1',        'Switch_Good_vs_Faults/1');
add_line(modelName, 'Switch_Defect_vs_Foreign/1', 'Switch_Good_vs_Faults/2');

add_block('simulink/Signal Routing/Manual Switch', [modelName '/Switch_Auto_vs_Manual'], ...
    'Position', [330, 55, 370, 105], 'sw', '1');
add_line(modelName, 'Mode_0_Auto_Mixed_Belt/1', 'Switch_Auto_vs_Manual/1');
add_line(modelName, 'Switch_Good_vs_Faults/1',  'Switch_Auto_vs_Manual/2');

% Operator E-Stop Auto-Clear vs Hard Latch Toggle
add_block('simulink/Sources/Constant', [modelName '/EStop_Auto_Clear_On'], ...
    'Value', '1', 'Position', [30, 290, 145, 320]);
add_block('simulink/Sources/Constant', [modelName '/EStop_Hard_Latch_On'], ...
    'Value', '0', 'Position', [30, 345, 145, 375]);
add_block('simulink/Signal Routing/Manual Switch', [modelName '/Switch_EStop_Mode'], ...
    'Position', [190, 305, 230, 355], 'sw', '1');
add_line(modelName, 'EStop_Auto_Clear_On/1', 'Switch_EStop_Mode/1');
add_line(modelName, 'EStop_Hard_Latch_On/1', 'Switch_EStop_Mode/2');

% =========================================================================
% 2. CENTER-LEFT: CLOSED-LOOP 96x96 CAMERA + UNIFIED EI_MODEL + PLC SORTER
% =========================================================================
% Zero-Order Hold + Unit Delay on physical Belt_Speed_mps feedback (samples continuous
% Simscape speed at 15 Hz and breaks algebraic loop cleanly; IC = 0.85 m/s at t = 0)
add_block('simulink/Discrete/Zero-Order Hold', [modelName '/Belt_Speed_ZOH'], ...
    'SampleTime', '1/15', 'Position', [285, 200, 325, 235]);

add_block('simulink/Discrete/Unit Delay', [modelName '/Belt_Feedback_15Hz'], ...
    'InitialCondition', '0.85', 'SampleTime', '1/15', ...
    'Position', [375, 200, 415, 235]);
add_line(modelName, 'Belt_Speed_ZOH/1', 'Belt_Feedback_15Hz/1');

% Overhead 96x96 RGB Conveyor Camera (outputs [9216 x 1] 0xRRGGBB frame + GT_Class)
add_block('simulink/User-Defined Functions/MATLAB System', [modelName '/Conveyor_Overhead_Camera'], ...
    'System', 'conveyor_camera_source', ...
    'Position', [470, 90, 650, 185]);
add_line(modelName, 'Switch_Auto_vs_Manual/1', 'Conveyor_Overhead_Camera/1');
add_line(modelName, 'Belt_Feedback_15Hz/1',    'Conveyor_Overhead_Camera/2');

% Unified Edge Impulse Model Block (Plugin 2 — FOMO 96x96 + Linear Tracking + Live Camera HUD!)
if bdIsLoaded('EdgeImpulse_Library')
    eiBlk = add_block('EdgeImpulse_Library/EI_Model', [modelName '/EI_Model'], ...
        'Position', [710, 70, 930, 180]);
else
    eiBlk = add_block('simulink/User-Defined Functions/MATLAB System', [modelName '/EI_Model'], ...
        'System', 'ei_model_codegen', ...
        'Position', [710, 70, 930, 180]);
end
set_param(eiBlk, ...
    'NumChannels',            '9216', ...
    'WindowSamples',          '1', ...
    'NumClasses',             '3', ...
    'SampleRateHz',           '0', ...
    'InferenceStrideSamples', '1', ...
    'ShowLiveHUD',            'on', ...
    'PrintPredictions',       'on');
add_line(modelName, 'Conveyor_Overhead_Camera/1', 'EI_Model/1');

% Terminate unused Anomaly port (Port 4) cleanly so zero unconnected-output warnings occur
add_block('simulink/Sinks/Terminator', [modelName '/Term_Anom'], ...
    'Position', [960, 195, 980, 215]);
add_line(modelName, 'EI_Model/4', 'Term_Anom/1');

% Closed-Loop Industrial PLC Sorter & Safety E-Stop Controller
add_block('simulink/User-Defined Functions/MATLAB System', [modelName '/Closed_Loop_PLC_Controller'], ...
    'System', 'conveyor_sorter_controller', ...
    'Position', [1035, 65, 1235, 185]);
add_line(modelName, 'EI_Model/1',          'Closed_Loop_PLC_Controller/1');
add_line(modelName, 'EI_Model/2',          'Closed_Loop_PLC_Controller/2');
add_line(modelName, 'EI_Model/3',          'Closed_Loop_PLC_Controller/3');
add_line(modelName, 'Switch_EStop_Mode/1', 'Closed_Loop_PLC_Controller/4');

% Live Numeric Readout Displays on Canvas
add_block('simulink/Sinks/Display', [modelName '/Live_Part_Counters_Good_Defect_EStop'], ...
    'Position', [1300, 145, 1410, 215]);
add_line(modelName, 'Closed_Loop_PLC_Controller/4', 'Live_Part_Counters_Good_Defect_EStop/1');

add_block('simulink/Signal Routing/Mux', [modelName '/Mux_Pred_Conf'], ...
    'Inputs', '2', 'Position', [995, 230, 1000, 270]);
add_line(modelName, 'EI_Model/1', 'Mux_Pred_Conf/1');
add_line(modelName, 'EI_Model/2', 'Mux_Pred_Conf/2');
add_block('simulink/Sinks/Display', [modelName '/Live_EI_Class_and_Confidence'], ...
    'Position', [1045, 225, 1150, 275]);
add_line(modelName, 'Mux_Pred_Conf/1', 'Live_EI_Class_and_Confidence/1');

% =========================================================================
% 3. MIDDLE-RIGHT: PHYSICAL SIMSCAPE 24V DC CONVEYOR BELT DRIVE
%    Steady-state @ 24V: omega = (2.0*24)/(1.6*0.5 + 4.0) = 10.0 rad/s
%    With Drum Radius = 0.085 m => Belt Speed = 0.850 m/s (0.00 m/s on E-Stop!)
% =========================================================================
add_block('nesl_utility/Solver Configuration', [modelName '/Solver_Config'], ...
    'Position', [450, 470, 505, 500]);

add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', ...
    [modelName '/Electrical_Ground'], 'Position', [555, 470, 585, 500]);

add_block('nesl_utility/Simulink-PS Converter', [modelName '/Sim_to_PS_Motor24V'], ...
    'Position', [450, 325, 495, 355]);
add_line(modelName, 'Closed_Loop_PLC_Controller/1', 'Sim_to_PS_Motor24V/1');

add_block('fl_lib/Electrical/Electrical Sources/Controlled Voltage Source', ...
    [modelName '/Conveyor_24V_Supply'], 'Position', [540, 350, 585, 405]);
add_line(modelName, 'Sim_to_PS_Motor24V/RConn1', 'Conveyor_24V_Supply/RConn1');

add_block('fl_lib/Electrical/Electrical Sensors/Current Sensor', ...
    [modelName '/Motor_Current_Sensor'], 'Position', [625, 315, 670, 355]);

add_block('fl_lib/Electrical/Electrical Elements/Resistor', ...
    [modelName '/Armature_R_1p6Ohm'], 'R', '1.6', ...
    'Position', [710, 320, 755, 350]);

add_block('fl_lib/Electrical/Electrical Elements/Inductor', ...
    [modelName '/Armature_L_5mH'], 'l', '0.005', ...
    'Position', [785, 320, 830, 350]);

add_block('fl_lib/Electrical/Electrical Elements/Rotational Electromechanical Converter', ...
    [modelName '/Conveyor_DC_Motor'], 'K', '2.0', ...
    'Position', [870, 340, 930, 415]);

% Wire Electrical Loop
add_line(modelName, 'Conveyor_24V_Supply/LConn1',  'Motor_Current_Sensor/LConn1');
add_line(modelName, 'Motor_Current_Sensor/RConn2', 'Armature_R_1p6Ohm/LConn1');
add_line(modelName, 'Armature_R_1p6Ohm/RConn1',    'Armature_L_5mH/LConn1');
add_line(modelName, 'Armature_L_5mH/RConn1',       'Conveyor_DC_Motor/LConn1');
add_line(modelName, 'Conveyor_DC_Motor/RConn1',    'Electrical_Ground/LConn1');
add_line(modelName, 'Conveyor_24V_Supply/RConn2',  'Electrical_Ground/LConn1');
add_line(modelName, 'Solver_Config/RConn1',        'Electrical_Ground/LConn1');

% Rotational Conveyor Roller Inertia + Belt Viscous Load + Speed Sensor
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', ...
    [modelName '/Rotational_Ground'], 'Position', [985, 470, 1015, 500]);

add_block('fl_lib/Mechanical/Rotational Elements/Inertia', ...
    [modelName '/Conveyor_Roller_Inertia'], 'inertia', '0.35', ...
    'w_specify', 'on', 'w', '10.0', ...
    'Position', [985, 295, 1030, 330]);

add_block('fl_lib/Mechanical/Rotational Elements/Rotational Damper', ...
    [modelName '/Conveyor_Belt_Load'], 'D', '0.50', ...
    'Position', [985, 395, 1030, 430]);

add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational Motion Sensor', ...
    [modelName '/Conveyor_Speed_Sensor'], 'Position', [1070, 340, 1120, 395]);

add_line(modelName, 'Conveyor_DC_Motor/LConn2',    'Conveyor_Roller_Inertia/LConn1');
add_line(modelName, 'Conveyor_DC_Motor/LConn2',    'Conveyor_Belt_Load/LConn1');
add_line(modelName, 'Conveyor_DC_Motor/LConn2',    'Conveyor_Speed_Sensor/LConn1');
add_line(modelName, 'Conveyor_DC_Motor/RConn2',    'Rotational_Ground/LConn1');
add_line(modelName, 'Conveyor_Belt_Load/RConn1',   'Rotational_Ground/LConn1');
add_line(modelName, 'Conveyor_Speed_Sensor/RConn1','Rotational_Ground/LConn1');

% Convert Shaft omega (rad/s) -> Linear Belt Velocity (m/s) via Drum Radius 0.085 m
add_block('nesl_utility/PS-Simulink Converter', [modelName '/PS_to_Omega'], ...
    'Position', [1170, 350, 1210, 380]);
add_line(modelName, 'Conveyor_Speed_Sensor/RConn2', 'PS_to_Omega/LConn1');

add_block('simulink/Math Operations/Gain', [modelName '/Drum_Radius_0p085m'], ...
    'Gain', '0.085', 'Position', [1270, 350, 1320, 380]);
add_line(modelName, 'PS_to_Omega/1', 'Drum_Radius_0p085m/1');

% CLOSE THE PHYSICAL VISION-TO-CONVEYOR LOOP!
add_line(modelName, 'Drum_Radius_0p085m/1', 'Belt_Speed_ZOH/1');

% Motor Armature Current (A)
add_block('nesl_utility/PS-Simulink Converter', [modelName '/PS_to_Sim_MotorI'], ...
    'Position', [705, 265, 745, 295]);
add_line(modelName, 'Motor_Current_Sensor/RConn1', 'PS_to_Sim_MotorI/LConn1');

% =========================================================================
% 4. BOTTOM: PHYSICAL SIMSCAPE PNEUMATIC DIVERTER CYLINDER ARM #1
%    45 N Solenoid Force against 375 N/m Return Spring => 120.0 mm Reject Stroke!
% =========================================================================
add_block('fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', ...
    [modelName '/Translational_Ground'], 'Position', [610, 685, 640, 715]);

add_block('nesl_utility/Simulink-PS Converter', [modelName '/Sim_to_PS_DiverterF'], ...
    'Position', [450, 565, 495, 595]);
add_line(modelName, 'Closed_Loop_PLC_Controller/2', 'Sim_to_PS_DiverterF/1');

add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Force Source', ...
    [modelName '/Pneumatic_Solenoid_Valve_1'], 'Position', [540, 580, 590, 635]);
add_line(modelName, 'Sim_to_PS_DiverterF/RConn1', 'Pneumatic_Solenoid_Valve_1/RConn1');

add_block('fl_lib/Mechanical/Translational Elements/Mass', ...
    [modelName '/Diverter_Arm_Mass_0p65kg'], 'mass', '0.65', ...
    'Position', [685, 535, 730, 570]);

add_block('fl_lib/Mechanical/Translational Elements/Translational Spring', ...
    [modelName '/Return_Spring_375Npm'], 'spr_rate', '375', ...
    'Position', [685, 595, 735, 625]);

add_block('fl_lib/Mechanical/Translational Elements/Translational Damper', ...
    [modelName '/Pneumatic_Cushion_Damper'], 'D', '32', ...
    'Position', [685, 650, 735, 680]);

add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Translational Motion Sensor', ...
    [modelName '/Diverter_Stroke_Sensor'], 'Position', [805, 580, 855, 635]);

% Connect Pneumatic Cylinder Translational Network to Solver via Translational Ground
% Note: Separate mechanical island gets its own Solver Configuration for Simscape
add_block('nesl_utility/Solver Configuration', [modelName '/Solver_Config_Pneumatic'], ...
    'Position', [450, 685, 505, 715]);

add_line(modelName, 'Pneumatic_Solenoid_Valve_1/LConn1', 'Diverter_Arm_Mass_0p65kg/LConn1');
add_line(modelName, 'Pneumatic_Solenoid_Valve_1/LConn1', 'Return_Spring_375Npm/LConn1');
add_line(modelName, 'Pneumatic_Solenoid_Valve_1/LConn1', 'Pneumatic_Cushion_Damper/LConn1');
add_line(modelName, 'Pneumatic_Solenoid_Valve_1/LConn1', 'Diverter_Stroke_Sensor/LConn1');

add_line(modelName, 'Pneumatic_Solenoid_Valve_1/RConn2', 'Translational_Ground/LConn1');
add_line(modelName, 'Return_Spring_375Npm/RConn1',       'Translational_Ground/LConn1');
add_line(modelName, 'Pneumatic_Cushion_Damper/RConn1',   'Translational_Ground/LConn1');
add_line(modelName, 'Diverter_Stroke_Sensor/RConn1',     'Translational_Ground/LConn1');
add_line(modelName, 'Solver_Config_Pneumatic/RConn1',    'Translational_Ground/LConn1');

% Convert Diverter Stroke (m) -> (mm)
add_block('nesl_utility/PS-Simulink Converter', [modelName '/PS_to_Stroke'], ...
    'Position', [905, 605, 945, 635]);
add_line(modelName, 'Diverter_Stroke_Sensor/RConn3', 'PS_to_Stroke/LConn1');

add_block('simulink/Math Operations/Gain', [modelName '/Stroke_m_to_mm'], ...
    'Gain', '1000', 'Position', [1005, 605, 1055, 635]);
add_line(modelName, 'PS_to_Stroke/1', 'Stroke_m_to_mm/1');

% =========================================================================
% 5. VERIFICATION SCOPE & WORKSPACE LOGGING
% =========================================================================
add_block('simulink/Signal Routing/Mux', [modelName '/Mux_GT_vs_Pred'], ...
    'Inputs', '2', 'Position', [1190, 520, 1195, 560]);
add_line(modelName, 'Conveyor_Overhead_Camera/2', 'Mux_GT_vs_Pred/1');
add_line(modelName, 'EI_Model/1',                 'Mux_GT_vs_Pred/2');

add_block('simulink/Sinks/Scope', [modelName '/Scope_Conveyor_ClosedLoop'], ...
    'NumInputPorts', '4', 'Position', [1255, 525, 1320, 645]);
add_line(modelName, 'Mux_GT_vs_Pred/1',             'Scope_Conveyor_ClosedLoop/1');
add_line(modelName, 'Drum_Radius_0p085m/1',         'Scope_Conveyor_ClosedLoop/2');
add_line(modelName, 'Stroke_m_to_mm/1',             'Scope_Conveyor_ClosedLoop/3');
add_line(modelName, 'Closed_Loop_PLC_Controller/3', 'Scope_Conveyor_ClosedLoop/4');

% Log telemetry to workspace for automated closed-loop verification plot
add_block('simulink/Sinks/To Workspace', [modelName '/Log_GT_vs_Pred'], ...
    'VariableName', 'log_gt_pred', 'SaveFormat', 'Timeseries', 'Position', [1355, 515, 1435, 540]);
add_line(modelName, 'Mux_GT_vs_Pred/1', 'Log_GT_vs_Pred/1');

add_block('simulink/Sinks/To Workspace', [modelName '/Log_Belt_Speed'], ...
    'VariableName', 'log_belt_mps', 'SaveFormat', 'Timeseries', 'Position', [1355, 555, 1435, 580]);
add_line(modelName, 'Drum_Radius_0p085m/1', 'Log_Belt_Speed/1');

add_block('simulink/Sinks/To Workspace', [modelName '/Log_Diverter_mm'], ...
    'VariableName', 'log_diverter_mm', 'SaveFormat', 'Timeseries', 'Position', [1355, 595, 1435, 620]);
add_line(modelName, 'Stroke_m_to_mm/1', 'Log_Diverter_mm/1');

add_block('simulink/Sinks/To Workspace', [modelName '/Log_Motor_Current'], ...
    'VariableName', 'log_motor_amps', 'SaveFormat', 'Timeseries', 'Position', [1355, 635, 1435, 660]);
add_line(modelName, 'PS_to_Sim_MotorI/1', 'Log_Motor_Current/1');

add_block('simulink/Sinks/To Workspace', [modelName '/Log_EStop_Alarm'], ...
    'VariableName', 'log_estop', 'SaveFormat', 'Timeseries', 'Position', [1355, 675, 1435, 700]);
add_line(modelName, 'Closed_Loop_PLC_Controller/3', 'Log_EStop_Alarm/1');

add_block('simulink/Sinks/To Workspace', [modelName '/Log_Part_Counts'], ...
    'VariableName', 'log_counts', 'SaveFormat', 'Timeseries', 'Position', [1355, 250, 1435, 275]);
add_line(modelName, 'Closed_Loop_PLC_Controller/4', 'Log_Part_Counts/1');

% Auto-route signal lines cleanly while preserving custom domain layout
try
    lineHandles = find_system(modelName, 'FindAll', 'on', 'Type', 'line');
    Simulink.BlockDiagram.routeLine(lineHandles);
catch
end

outSlx = fullfile(baseDir, [modelName '.slx']);
save_system(modelName, outSlx);
fprintf('SUCCESS: Saved flat-canvas Simscape Conveyor Vision Sorter model to:\n  %s\n', outSlx);
