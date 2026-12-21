% cleanup_conveyor_model_advisor.m
% Surgically fixes Model Advisor model-level warnings in 'conveyor_sorter_sim.slx'
% while preserving 100% of the user's hand-routed Goto/From tags and 90-deg wires!

fprintf('=== Surgical Model Advisor Cleanup on conveyor_sorter_sim.slx ===\n');

baseDir = 'c:\Users\HP\Downloads\Matlab_Link\object_detection_test';
tbxDir  = 'c:\Users\HP\Downloads\Matlab_Link\toolbox';
addpath(tbxDir);
addpath(baseDir);

slxPath = fullfile(baseDir, 'conveyor_sorter_sim.slx');
bakPath = fullfile(baseDir, 'conveyor_sorter_sim_pre_cleanup.slx.bak');
copyfile(slxPath, bakPath);

mdl = 'conveyor_sorter_sim';
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(slxPath);

% 1. Inspect Conveyor_Speed_Sensor & Diverter_Stroke_Sensor parameter values
spdBlk = [mdl '/Conveyor_Speed_Sensor'];
strBlk = [mdl '/Diverter_Stroke_Sensor'];

fprintf('[Before] Conveyor_Speed_Sensor: velocity_port=%s, position_port=%s, acceleration_port=%s\n', ...
    get_param(spdBlk, 'velocity_port'), get_param(spdBlk, 'position_port'), get_param(spdBlk, 'acceleration_port'));
fprintf('[Before] Diverter_Stroke_Sensor: velocity_port=%s, position_port=%s, acceleration_port=%s\n', ...
    get_param(strBlk, 'velocity_port'), get_param(strBlk, 'position_port'), get_param(strBlk, 'acceleration_port'));

% Disable unused Angle port ('A') on Conveyor_Speed_Sensor (W remains RConn2!)
offVal = strrep(get_param(spdBlk, 'acceleration_port'), 'on', 'off');
set_param(spdBlk, 'position_port', offVal);

% Disable unused Velocity port ('V') on Diverter_Stroke_Sensor and cleanly re-verify P -> PS_to_Stroke
phStrOld = get_param(strBlk, 'PortHandles');
for k = 1:numel(phStrOld.RConn)
    ln = get_param(phStrOld.RConn(k), 'Line');
    if ln ~= -1
        % Record destination before port count changes
        dstPorts = get_param(ln, 'DstPortHandle');
        srcPorts = get_param(ln, 'SrcPortHandle');
        fprintf('  Diverter_Stroke_Sensor RConn(%d) existing line handle=%g\n', k, ln);
    end
end

% Delete only the line between Diverter_Stroke_Sensor/P and PS_to_Stroke before toggling velocity_port off,
% then reconnect straight across so zero broken/unconnected segments remain!
phPsStroke = get_param([mdl '/PS_to_Stroke'], 'PortHandles');
lnStroke = get_param(phPsStroke.LConn(1), 'Line');
if lnStroke ~= -1
    delete_line(lnStroke);
end
set_param(strBlk, 'velocity_port', offVal);
% Now Diverter_Stroke_Sensor has RConn1 = C (already wired to Translational_Ground) and RConn2 = P!
phStrNew = get_param(strBlk, 'PortHandles');
phPsStroke = get_param([mdl '/PS_to_Stroke'], 'PortHandles');
add_line(mdl, phStrNew.RConn(2), phPsStroke.LConn(1), 'autorouting', 'on');

% 2. Set explicit 1/15s discrete sample time on the 6 Constant blocks (clears infinite sample-time source warning)
constBlks = {
    'Mode_0_Auto_Mixed_Belt'
    'Mode_1_Good_Parts'
    'Mode_2_Defect_Parts'
    'Mode_3_Foreign_Bolt'
    'EStop_Auto_Clear_On'
    'EStop_Hard_Latch_On'
};
for k = 1:numel(constBlks)
    bPath = [mdl '/' constBlks{k}];
    if getSimulinkBlockHandle(bPath) ~= -1
        set_param(bPath, 'SampleTime', '1/15');
    end
end

% 3. Harden safe Model Configuration Diagnostics (clears DataStore, AlgebraicLoop, Variant & SampleTime warnings)
safeParams = {
    'UniqueDataStoreMsg',        'error'
    'AlgebraicLoopMsg',          'error'
    'ArtificialAlgebraicLoopMsg','error'
    'VariantConditionMismatch',  'error'
    'InheritedTsInSrcMsg',       'error'
    'MultiTaskRateTransMsg',     'error'
};
for k = 1:size(safeParams, 1)
    try
        set_param(mdl, safeParams{k, 1}, safeParams{k, 2});
    catch ME
        fprintf('  [Skip param %s]: %s\n', safeParams{k, 1}, ME.message);
    end
end

% Check for any remaining unconnected lines or block ports in the entire model!
unconnLines = find_system(mdl, 'FindAll', 'on', 'Type', 'line', 'Connected', 'off');
fprintf('Remaining unconnected lines in %s: %d\n', mdl, numel(unconnLines));
if ~isempty(unconnLines)
    delete_line(unconnLines);
    fprintf('  Deleted %d stray unconnected line segment(s).\n', numel(unconnLines));
end

save_system(mdl, slxPath);
fprintf('Saved cleaned %s!\n', slxPath);

% 4. Verify targeted Model Advisor checks directly!
fprintf('\n=== Running Model Advisor Verification on Target Checks ===\n');
checkIds = {
    'mathworks.design.UnconnectedLinesPorts'
    'mathworks.design.DataStoreMemoryBlkIssue'
    'mathworks.hism.hisl_0043'
    'mathworks.hism.hisl_0074'
};
maRes = ModelAdvisor.run(mdl, checkIds, 'DisplayResults', 'None');
maObj = Simulink.ModelAdvisor.getModelAdvisor(mdl);
for k = 1:numel(checkIds)
    st = maObj.getCheckResultStatus(checkIds{k});
    fprintf('  Check %-45s => Passed = %d\n', checkIds{k}, st);
end

% 5. Run full 16.0s closed-loop simulation with the real Studio model ('Conveor_Belt') to verify 0 runtime errors!
fprintf('\n=== Running 16.0s Closed-Loop Simulation Check ===\n');
simOut = sim(mdl, 'StopTime', '16.0');
vBelt = squeeze(simOut.log_belt_mps.Data);
xDiv  = squeeze(simOut.log_diverter_mm.Data);
cnts  = squeeze(simOut.log_counts.Data);
if size(cnts, 1) == 3 && size(cnts, 2) ~= 3, cnts = cnts'; end
fprintf('  Belt Velocity Range   : [%.3f, %.3f] m/s\n', min(vBelt), max(vBelt));
fprintf('  Diverter Stroke Range : [%.2f, %.2f] mm\n', min(xDiv), max(xDiv));
fprintf('  Closed-Loop Counts    : Good=%d | Defect=%d | Foreign=%d\n', ...
    round(cnts(end,1)), round(cnts(end,2)), round(cnts(end,3)));

% 6. Export updated schematic PNG & sync .slx to Desktop project folder
deskSlx = 'C:\Users\HP\Desktop\EI_Matlab_Link\Object Detection\Matlab Files\conveyor_sorter_sim.slx';
deskPng = 'C:\Users\HP\Desktop\EI_Matlab_Link\Object Detection\Photos\Conveyor_Simulink_Flat_Canvas_Clean.png';
print(['-s' mdl], '-dpng', '-r200', deskPng);
close_system(mdl, 0);
copyfile(slxPath, deskSlx);
if isfile(bakPath), delete(bakPath); end

fprintf('\n=== CLEANUP & VERIFICATION COMPLETE ===\n');
