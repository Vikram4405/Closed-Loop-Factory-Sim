function out = generate_conveyor_video(recordingsDir)
% generate_conveyor_video
% Renders two synchronized MP4 videos of the Factory Conveyor Belt Vision
% Dataset (96x96 RGB) moving continuously left-to-right on the belt:
%
%   1) Conveyor_Raw_96x96_Stream.mp4 (96x96 RGB @ 15 FPS, 240 frames / 16s)
%      - Clean, unannotated 96x96 RGB camera stream using the exact dataset
%        visuals (good_part, defect_part, foreign_object, multi-object &
%        empty belt intervals).
%      - Ready to upload directly into Edge Impulse Studio -> Post-processing
%        (Object Tracking & Tripwire Object Counting)!
%
%   2) Conveyor_Postprocessing_Visual_Demo.mp4 (1280x720 HD @ 15 FPS, 16s)
%      - Side-by-side visual demonstration showing:
%          * Left : Live 96x96 Conveyor Camera Feed + FOMO Bounding Boxes &
%                   Centroids + Post-Processing SORT Track IDs (#1..#9) +
%                   Motion Trails + Vertical Inspection Tripwire (x = 58).
%          * Right: Live Post-Processing Object Counters, Belt Velocity &
%                   Closed-Loop Actuator Status (Pass Gate / Pneumatic
%                   Diverter Arm #1 / Emergency Belt Stop & Alarm).

if nargin < 1 || isempty(recordingsDir)
    recordingsDir = 'C:\Users\HP\Desktop\EI_Matlab_Link\Object Detection\Recordings';
end
if ~exist(recordingsDir, 'dir')
    mkdir(recordingsDir);
end
photosDir = fullfile(fileparts(recordingsDir), 'Photos');
if ~exist(photosDir, 'dir')
    mkdir(photosDir);
end

rawMp4Path  = fullfile(recordingsDir, 'Conveyor_Raw_96x96_Stream.mp4');
demoMp4Path = fullfile(recordingsDir, 'Conveyor_Postprocessing_Visual_Demo.mp4');
snapPngPath = fullfile(photosDir,     'Conveyor_Postprocessing_Keyframe.png');

fprintf('=========================================================================\n');
fprintf('  Rendering Factory Conveyor Moving Dataset & Post-Processing Videos     \n');
fprintf('  Output Folder: %s\n', recordingsDir);
fprintf('=========================================================================\n');

rng(2026);
H = 96;
W = 96;
fps = 15;
nFrames = 240; % 16.0 seconds @ 15 FPS
tripwireX = 58; % Inspection & actuation line in 96x96 camera coordinates

% Schedule of physical items placed along the continuous belt coordinate (s0)
% Belt moves left-to-right; camera views belt window [beltPos, beltPos + 96].
% An object at belt coordinate sObj appears at camera cx = sObj - beltPos.
% Wait: as belt moves LEFT-TO-RIGHT (+x), each object's cx INCREASES with beltPos!
% Specifically: cx(t) = s0 + beltPos(t), so items with negative s0 enter from left (cx < 0 -> cx > 96).
items = [
    struct('id', 1, 'cls', 'good_part',      's0',  -10, 'cy', 48, 'rad', 11, 'ang',  0.00, 'conf', 0.98, 'crossed', false)
    struct('id', 2, 'cls', 'good_part',      's0',  -75, 'cy', 34, 'rad', 11, 'ang',  0.00, 'conf', 0.97, 'crossed', false)
    struct('id', 3, 'cls', 'defect_part',    's0', -135, 'cy', 56, 'rad', 11, 'ang',  0.18, 'conf', 0.95, 'crossed', false)
    struct('id', 4, 'cls', 'good_part',      's0', -205, 'cy', 32, 'rad', 10, 'ang',  0.00, 'conf', 0.96, 'crossed', false)
    struct('id', 5, 'cls', 'defect_part',    's0', -228, 'cy', 64, 'rad', 11, 'ang', -0.21, 'conf', 0.94, 'crossed', false)
    struct('id', 6, 'cls', 'foreign_object', 's0', -305, 'cy', 47, 'rad', 11, 'ang',  0.65, 'conf', 0.97, 'crossed', false)
    struct('id', 7, 'cls', 'good_part',      's0', -385, 'cy', 50, 'rad', 12, 'ang',  0.00, 'conf', 0.99, 'crossed', false)
    struct('id', 8, 'cls', 'defect_part',    's0', -445, 'cy', 37, 'rad', 11, 'ang',  0.12, 'conf', 0.96, 'crossed', false)
    struct('id', 9, 'cls', 'good_part',      's0', -470, 'cy', 65, 'rad', 10, 'ang',  0.00, 'conf', 0.95, 'crossed', false)
];

% Track history for smooth post-processing trajectory tails
trails = cell(1, numel(items));

% Open MPEG-4 writers
vwRaw = VideoWriter(rawMp4Path, 'MPEG-4');
vwRaw.FrameRate = fps;
vwRaw.Quality   = 98;
open(vwRaw);

vwDemo = VideoWriter(demoMp4Path, 'MPEG-4');
vwDemo.FrameRate = fps;
vwDemo.Quality   = 95;
open(vwDemo);

% Prepare offscreen HD figure (1280 x 720)
fig = figure('Color', [0.07 0.09 0.12], 'Position', [60, 60, 1280, 720], ...
    'Visible', 'off', 'InvertHardcopy', 'off');

% Left Axes: Live 96x96 Conveyor Camera + Post-Processing Overlay
axCam = axes('Parent', fig, 'Position', [0.04, 0.11, 0.44, 0.78]);
hImg = imshow(zeros(H, W, 3, 'uint8'), 'Parent', axCam, 'InitialMagnification', 'fit');
set(axCam, 'XLim', [0.5, W + 0.5], 'YLim', [0.5, H + 0.5]);
hold(axCam, 'on');
title(axCam, 'LIVE 96x96 CONVEYOR CAMERA  +  FOMO POST-PROCESSING (TRACKING & TRIPWIRE)', ...
    'Color', [0.92 0.95 1.0], 'FontSize', 11.5, 'FontWeight', 'bold', 'Interpreter', 'none');

% Static tripwire line on camera view
hTripLine = plot(axCam, [tripwireX, tripwireX], [12, H - 11], '--', ...
    'Color', [0.30 0.85 1.00], 'LineWidth', 2.0);
text(axCam, tripwireX - 1, 8, 'ACTUATION TRIPWIRE', ...
    'Color', [0.35 0.90 1.00], 'FontSize', 8, 'FontWeight', 'bold', ...
    'HorizontalAlignment', 'center', 'Interpreter', 'none');

% Right Top Axes: Belt Speed & Diverter / E-Stop Waveform Strip
axTele = axes('Parent', fig, 'Position', [0.53, 0.52, 0.43, 0.36], ...
    'Color', [0.05 0.07 0.10], 'XColor', [0.8 0.85 0.9], 'YColor', [0.8 0.85 0.9], ...
    'GridColor', [0.25 0.30 0.36], 'FontSize', 9.5);
hold(axTele, 'on'); grid(axTele, 'on');
xlim(axTele, [0, nFrames / fps]);
ylim(axTele, [-0.15, 2.35]);
xlabel(axTele, 'Simulation Time (s)', 'Color', [0.8 0.85 0.9]);
ylabel(axTele, 'Normalized State', 'Color', [0.8 0.85 0.9]);
title(axTele, 'CLOSED-LOOP CONVEYOR VELOCITY & ACTUATOR PULSES', ...
    'Color', [0.92 0.95 1.0], 'FontSize', 11, 'FontWeight', 'bold', 'Interpreter', 'none');

hLineBelt = plot(axTele, nan, nan, '-', 'Color', [0.20 0.92 0.55], 'LineWidth', 2.0, 'DisplayName', 'Belt Speed (m/s)');
hLineDiv  = plot(axTele, nan, nan, '-', 'Color', [1.00 0.42 0.20], 'LineWidth', 2.0, 'DisplayName', 'Diverter Arm #1');
hLineStop = plot(axTele, nan, nan, '-', 'Color', [1.00 0.90 0.18], 'LineWidth', 2.2, 'DisplayName', 'E-Stop Latch');
lg = legend(axTele, [hLineBelt, hLineDiv, hLineStop], 'Location', 'northeast');
set(lg, 'TextColor', [0.92 0.95 1.0], 'Color', [0.09 0.12 0.16], 'EdgeColor', [0.25 0.3 0.38], 'FontSize', 8.5);

% Right Bottom Panel: Post-Processing Object Counters & Actuation Status Card
axCard = axes('Parent', fig, 'Position', [0.53, 0.11, 0.43, 0.33], ...
    'Color', [0.05 0.07 0.10], 'XTick', [], 'YTick', [], ...
    'XLim', [0, 1], 'YLim', [0, 1], 'Box', 'on', ...
    'XColor', [0.25 0.32 0.42], 'YColor', [0.25 0.32 0.42]);
hold(axCard, 'on');

text(axCard, 0.04, 0.88, 'POST-PROCESSING OBJECT COUNTERS & ACTUATOR COMMAND', ...
    'Color', [0.70 0.82 0.98], 'FontSize', 10.5, 'FontWeight', 'bold', 'Interpreter', 'none');

hCntGood = text(axCard, 0.05, 0.68, 'GOOD PARTS PASSED   :  0', ...
    'Color', [0.20 0.95 0.50], 'FontSize', 12, 'FontWeight', 'bold', 'FontName', 'Consolas', 'Interpreter', 'none');
hCntDef  = text(axCard, 0.05, 0.50, 'DEFECTS DIVERTED    :  0', ...
    'Color', [1.00 0.35 0.30], 'FontSize', 12, 'FontWeight', 'bold', 'FontName', 'Consolas', 'Interpreter', 'none');
hCntFor  = text(axCard, 0.05, 0.32, 'FOREIGN E-STOPS     :  0', ...
    'Color', [1.00 0.90 0.20], 'FontSize', 12, 'FontWeight', 'bold', 'FontName', 'Consolas', 'Interpreter', 'none');

hActBox = rectangle(axCard, 'Position', [0.04, 0.05, 0.92, 0.19], ...
    'Curvature', 0.15, 'FaceColor', [0.10 0.24 0.18], 'EdgeColor', [0.20 0.85 0.50], 'LineWidth', 1.8);
hActTxt = text(axCard, 0.50, 0.145, 'ACTUATOR: MAIN CONVEYOR RUNNING (PASS GATE OPEN)', ...
    'Color', [1 1 1], 'FontSize', 10.5, 'FontWeight', 'bold', ...
    'HorizontalAlignment', 'center', 'Interpreter', 'none');

% Footer caption
annotation(fig, 'textbox', [0.04, 0.02, 0.92, 0.05], ...
    'String', 'Edge Impulse FOMO (96x96 RGB) + SORT Kalman Object Tracking + Tripwire Counting -> Simulink Closed-Loop Pneumatic Sorter & E-Stop', ...
    'Color', [0.65 0.72 0.82], 'FontSize', 9.5, 'EdgeColor', 'none', 'HorizontalAlignment', 'center');

colorMap = containers.Map( ...
    {'good_part', 'defect_part', 'foreign_object'}, ...
    {[0.18 0.96 0.48], [1.00 0.28 0.25], [1.00 0.90 0.18]});

% State variables for continuous conveyor motion & closed-loop actuation
beltPos      = 0.0;
nomSpeedPx   = 2.55; % pixels per frame (~38.25 px/s)
eStopFrames  = 0;
divertFrames = 0;
passFrames   = 0;

cntGood = 0;
cntDef  = 0;
cntFor  = 0;

tHist    = zeros(1, nFrames);
beltHist = zeros(1, nFrames);
divHist  = zeros(1, nFrames);
stopHist = zeros(1, nFrames);

dynHandles = gobjects(0);

for f = 1:nFrames
    tNow = (f - 1) / fps;
    tHist(f) = tNow;

    % Determine belt velocity (E-Stop halts the belt for ~1.1s while debris alarm triggers, then auto-clears)
    if eStopFrames > 0
        curSpeedPx = 0.0;
        eStopFrames = eStopFrames - 1;
    else
        curSpeedPx = nomSpeedPx;
    end
    beltPos = beltPos + curSpeedPx;

    % 1) Render raw 96x96 conveyor frame at current belt phase
    rawImg = renderConveyorBackground(H, W, beltPos);

    activeDetections = struct('id', {}, 'cls', {}, 'box', {}, 'cx', {}, 'cy', {}, 'conf', {});

    for k = 1:numel(items)
        cx = items(k).s0 + beltPos;
        cy = items(k).cy;
        rad = items(k).rad;

        % Render object if any part of it (including shadow) overlaps [1..W]
        if (cx + rad + 4 >= 1) && (cx - rad - 4 <= W)
            [rawImg, bx] = drawMovingConveyorObject(rawImg, items(k).cls, cx, cy, rad, items(k).ang);

            % FOMO detects object once its center is well inside camera FOV [10..W-8]
            if cx >= 10 && cx <= (W - 8)
                detIdx = numel(activeDetections) + 1;
                activeDetections(detIdx).id   = items(k).id;
                activeDetections(detIdx).cls  = items(k).cls;
                activeDetections(detIdx).box  = bx;
                activeDetections(detIdx).cx   = cx;
                activeDetections(detIdx).cy   = cy;
                % Slight realistic confidence shimmer (+/- 0.01)
                cVal = min(0.99, max(0.88, items(k).conf + 0.01 * sin(0.5 * f + k)));
                activeDetections(detIdx).conf = cVal;

                trails{k} = [trails{k}; cx, cy]; %#ok<AGROW>
                if size(trails{k}, 1) > 14
                    trails{k} = trails{k}(end-13:end, :);
                end

                % Check post-processing tripwire crossing!
                if ~items(k).crossed && cx >= tripwireX
                    items(k).crossed = true;
                    switch items(k).cls
                        case 'good_part'
                            cntGood = cntGood + 1;
                            passFrames = 10;
                        case 'defect_part'
                            cntDef = cntDef + 1;
                            divertFrames = 14; % Pneumatic Diverter Arm #1 pulse
                        case 'foreign_object'
                            cntFor = cntFor + 1;
                            eStopFrames = 18;  % Emergency Belt Stop latch (~1.2s)
                    end
                end
            end
        end
    end

    rawImg = addCameraNoiseAndVignette(rawImg);

    % Write clean 96x96 RGB frame to raw stream MP4
    writeVideo(vwRaw, rawImg);

    % 2) Update HD Post-Processing Visual Dashboard
    set(hImg, 'CData', rawImg);

    % Clear previous frame's dynamic bounding-box / track graphics
    for hIdx = 1:numel(dynHandles)
        if isgraphics(dynHandles(hIdx))
            delete(dynHandles(hIdx));
        end
    end
    dynHandles = gobjects(0);

    % Draw active FOMO detections + SORT Track IDs + Motion Trails
    for d = 1:numel(activeDetections)
        det = activeDetections(d);
        cCol = colorMap(det.cls);
        bx = det.box;

        % Trajectory trail
        tr = trails{det.id};
        if size(tr, 1) >= 2
            dynHandles(end+1) = plot(axCam, tr(:, 1), tr(:, 2), '-', ...
                'Color', [cCol, 0.75], 'LineWidth', 1.8); %#ok<AGROW>
        end

        % Bounding box (convert 0-indexed top-left to MATLAB 1-indexed image coords)
        dynHandles(end+1) = rectangle(axCam, ...
            'Position', [bx.x + 0.5, bx.y + 0.5, bx.width, bx.height], ...
            'EdgeColor', cCol, 'LineWidth', 2.2); %#ok<AGROW>

        % FOMO centroid marker
        dynHandles(end+1) = plot(axCam, det.cx, det.cy, 'o', ...
            'MarkerSize', 6, 'MarkerFaceColor', cCol, 'MarkerEdgeColor', 'k', 'LineWidth', 1.0); %#ok<AGROW>

        % Track ID + Class + Confidence tag
        shortTag = sprintf('#%d %s (%.0f%%)', det.id, strrep(det.cls, '_part', ''), det.conf * 100);
        ty = max(14, bx.y - 2.5);
        tx = min(W - 26, max(2, bx.x));
        dynHandles(end+1) = text(axCam, tx, ty, shortTag, ...
            'Color', cCol, 'BackgroundColor', [0.05 0.07 0.10], 'Margin', 1.5, ...
            'FontSize', 8.0, 'FontWeight', 'bold', 'Interpreter', 'none'); %#ok<AGROW>
    end

    % Highlight tripwire flash on trigger
    if eStopFrames > 0
        set(hTripLine, 'Color', [1.00 0.90 0.18], 'LineWidth', 3.0);
    elseif divertFrames > 0
        set(hTripLine, 'Color', [1.00 0.32 0.28], 'LineWidth', 2.8);
    elseif passFrames > 0
        set(hTripLine, 'Color', [0.20 0.98 0.52], 'LineWidth', 2.6);
    else
        set(hTripLine, 'Color', [0.30 0.85 1.00], 'LineWidth', 2.0);
    end

    % Update Telemetry Histories
    beltVelMps  = (curSpeedPx / nomSpeedPx) * 0.85; % 0.85 m/s nominal conveyor speed
    divState    = double(divertFrames > 0) * 1.45;
    eStopState  = double(eStopFrames > 0)  * 2.05;

    beltHist(f) = beltVelMps;
    divHist(f)  = divState;
    stopHist(f) = eStopState;

    set(hLineBelt, 'XData', tHist(1:f), 'YData', beltHist(1:f));
    set(hLineDiv,  'XData', tHist(1:f), 'YData', divHist(1:f));
    set(hLineStop, 'XData', tHist(1:f), 'YData', stopHist(1:f));

    % Update Counter Readouts & Actuator Banner
    set(hCntGood, 'String', sprintf('GOOD PARTS PASSED   :  %d', cntGood));
    set(hCntDef,  'String', sprintf('DEFECTS DIVERTED    :  %d   [REJECT BIN #1]', cntDef));
    set(hCntFor,  'String', sprintf('FOREIGN E-STOPS     :  %d   [SAFETY HALT]', cntFor));

    if eStopFrames > 0
        set(hActBox, 'FaceColor', [0.38 0.28 0.04], 'EdgeColor', [1.00 0.90 0.18]);
        set(hActTxt, 'String', 'ACTUATOR: [!] EMERGENCY BELT STOP & ALARM — FOREIGN DEBRIS!', ...
            'Color', [1.00 0.95 0.40]);
    elseif divertFrames > 0
        set(hActBox, 'FaceColor', [0.36 0.10 0.10], 'EdgeColor', [1.00 0.32 0.28]);
        set(hActTxt, 'String', 'ACTUATOR: PNEUMATIC DIVERTER ARM #1 FIRED -> REJECT BIN!', ...
            'Color', [1.00 0.78 0.75]);
        divertFrames = divertFrames - 1;
    elseif passFrames > 0
        set(hActBox, 'FaceColor', [0.08 0.30 0.18], 'EdgeColor', [0.20 0.96 0.52]);
        set(hActTxt, 'String', 'ACTUATOR: GOOD PART VERIFIED -> PASS GATE (MAIN CONVEYOR)', ...
            'Color', [0.75 1.00 0.85]);
        passFrames = passFrames - 1;
    else
        set(hActBox, 'FaceColor', [0.09 0.16 0.22], 'EdgeColor', [0.30 0.75 0.95]);
        set(hActTxt, 'String', 'ACTUATOR: MAIN CONVEYOR RUNNING (0.85 m/s) — MONITORING...', ...
            'Color', [0.88 0.94 1.00]);
    end

    drawnow;
    fr = getframe(fig);
    frameRgb = fr.cdata;
    if size(frameRgb, 1) ~= 720 || size(frameRgb, 2) ~= 1280
        frameRgb = imresize(frameRgb, [720, 1280]);
    end
    writeVideo(vwDemo, frameRgb);

    % Save a crisp keyframe PNG right when dual objects / defect diverter is active (around frame 115)
    if f == 112
        imwrite(frameRgb, snapPngPath);
    end
end

close(vwRaw);
close(vwDemo);
delete(fig);

out = struct( ...
    'raw_mp4',      rawMp4Path, ...
    'demo_mp4',     demoMp4Path, ...
    'keyframe_png', snapPngPath, ...
    'num_frames',   nFrames, ...
    'fps',          fps);

fprintf('\n=========================================================================\n');
fprintf('  CONVEYOR VIDEOS GENERATED SUCCESSFULLY!                                \n');
fprintf('  1) Visual Post-Processing Demo (1280x720 MP4) : %s\n', demoMp4Path);
fprintf('  2) Raw 96x96 Camera Stream (EI Post-Proc MP4) : %s\n', rawMp4Path);
fprintf('  3) Keyframe Preview Snapshot (PNG)            : %s\n', snapPngPath);
fprintf('=========================================================================\n');
end

%% ========================================================================
%  Exact Dataset Background & Object Renderers (Rigid Angle for Video)
%% ========================================================================
function img = renderConveyorBackground(H, W, phase)
    [X, Y] = meshgrid(1:W, 1:H);
    imgD = zeros(H, W, 3);

    % Dark charcoal rubber belt surface (rows 12..85) scrolling left-to-right (+X)
    baseGray = 0.20 + 0.025 * sin(2*pi*(X - phase)/16) + 0.010 * randn(H, W);
    imgD(:, :, 1) = baseGray;
    imgD(:, :, 2) = baseGray * 1.02;
    imgD(:, :, 3) = baseGray * 1.06;

    % Periodic vertical rubber conveyor cleats / ribs moving left-to-right with beltPos
    cleatMask = abs(mod(X - phase, 24) - 12) < 1.3;
    for c = 1:3
        ch = imgD(:, :, c);
        ch(cleatMask) = ch(cleatMask) + 0.07;
        imgD(:, :, c) = ch;
    end

    % Brushed stainless-steel top & bottom guide rails (rows 1..11 and 86..96)
    railMask = (Y <= 11) | (Y >= H - 10);
    railGrad = 0.52 + 0.12 * cos(2*pi*Y/11);
    for c = 1:3
        ch = imgD(:, :, c);
        ch(railMask) = railGrad(railMask) + 0.015 * randn(sum(railMask(:)), 1);
        imgD(:, :, c) = ch;
    end

    % Inner yellow/dark safety edge stripe along guide rails
    edgeMask = (Y == 12) | (Y == H - 11);
    imgD(:, :, 1) = imgD(:, :, 1) + 0.25 * edgeMask;
    imgD(:, :, 2) = imgD(:, :, 2) + 0.20 * edgeMask;

    img = im2uint8(min(max(imgD, 0), 1));
end

function [img, box] = drawMovingConveyorObject(img, clsName, cx, cy, rad, ang)
    [H, W, ~] = size(img);
    [X, Y] = meshgrid(1:W, 1:H);
    imgD = im2double(img);

    dx = X - cx;
    dy = Y - cy;
    dist = sqrt(dx.^2 + dy.^2);

    % Soft offset drop shadow under every 3D object
    shDist = sqrt((dx - 2.2).^2 + (dy - 2.2).^2);
    shMask = shDist <= (rad + 1.5);
    for c = 1:3
        ch = imgD(:, :, c);
        ch(shMask) = ch(shMask) * 0.55;
        imgD(:, :, c) = ch;
    end

    switch clsName
        case 'good_part'
            ringMask = (dist <= rad) & (dist >= rad * 0.36);
            boreMask = (dist < rad * 0.36);
            bevel    = 0.78 + 0.25 * (-(dx + dy) / max(rad * 1.4, 1));

            rCh = imgD(:, :, 1); gCh = imgD(:, :, 2); bCh = imgD(:, :, 3);
            rCh(ringMask) = 0.10 * bevel(ringMask);
            gCh(ringMask) = 0.76 * bevel(ringMask);
            bCh(ringMask) = 0.58 * bevel(ringMask);

            rimMask = abs(dist - rad + 1.0) < 1.1;
            rCh(rimMask) = 0.45; gCh(rimMask) = 0.96; bCh(rimMask) = 0.82;

            rCh(boreMask) = 0.10; gCh(boreMask) = 0.12; bCh(boreMask) = 0.14;
            imgD(:, :, 1) = rCh; imgD(:, :, 2) = gCh; imgD(:, :, 3) = bCh;

            x0 = max(1, round(cx - rad));
            y0 = max(1, round(cy - rad));
            x1 = min(W, round(cx + rad));
            y1 = min(H, round(cy + rad));

        case 'defect_part'
            rx =  dx * cos(ang) + dy * sin(ang);
            ry = -dx * sin(ang) + dy * cos(ang);
            sqMask = (abs(rx) <= rad * 0.92) & (abs(ry) <= rad * 0.92) & ((rx.^2 + ry.^2) <= (rad * 1.22)^2);

            rCh = imgD(:, :, 1); gCh = imgD(:, :, 2); bCh = imgD(:, :, 3);
            heatGrad = exp(-(dist.^2) / (2 * (rad * 0.7)^2));
            rCh(sqMask) = 0.78 + 0.20 * heatGrad(sqMask);
            gCh(sqMask) = 0.22 + 0.15 * (1 - heatGrad(sqMask));
            bCh(sqMask) = 0.12;

            crackMask = sqMask & (abs(ry - 0.35 * rx - 1.2 * sin(rx * 0.7)) < 1.5);
            rCh(crackMask) = 0.08; gCh(crackMask) = 0.05; bCh(crackMask) = 0.05;
            imgD(:, :, 1) = rCh; imgD(:, :, 2) = gCh; imgD(:, :, 3) = bCh;

            x0 = max(1, round(cx - rad));
            y0 = max(1, round(cy - rad));
            x1 = min(W, round(cx + rad));
            y1 = min(H, round(cy + rad));

        case 'foreign_object'
            rx =  dx * cos(ang) + dy * sin(ang);
            ry = -dx * sin(ang) + dy * cos(ang);

            shaftMask = (abs(rx) <= rad * 1.05) & (abs(ry) <= rad * 0.30);
            headMask  = (abs(rx + rad * 0.75) <= rad * 0.42) & (abs(ry) <= rad * 0.58);
            boltMask  = shaftMask | headMask;

            rCh = imgD(:, :, 1); gCh = imgD(:, :, 2); bCh = imgD(:, :, 3);
            spec = 0.85 + 0.15 * cos(ry * 0.9);
            rCh(boltMask) = 0.95 * spec(boltMask);
            gCh(boltMask) = 0.82 * spec(boltMask);
            bCh(boltMask) = 0.14;

            threadMask = shaftMask & (mod(round(rx + 50), 3) == 0);
            rCh(threadMask) = 0.65; gCh(threadMask) = 0.52;
            imgD(:, :, 1) = rCh; imgD(:, :, 2) = gCh; imgD(:, :, 3) = bCh;

            [rows, cols] = find(boltMask);
            if isempty(rows)
                x0 = max(1, round(cx - rad));
                y0 = max(1, round(cy - rad));
                x1 = min(W, round(cx + rad));
                y1 = min(H, round(cy + rad));
            else
                x0 = max(1, min(cols) - 1);
                y0 = max(1, min(rows) - 1);
                x1 = min(W, max(cols) + 1);
                y1 = min(H, max(rows) + 1);
            end
    end

    img = im2uint8(min(max(imgD, 0), 1));

    box = struct( ...
        'label',  clsName, ...
        'x',      max(0, x0 - 1), ...
        'y',      max(0, y0 - 1), ...
        'width',  max(4, x1 - x0 + 1), ...
        'height', max(4, y1 - y0 + 1));
end

function img = addCameraNoiseAndVignette(img)
    [H, W, ~] = size(img);
    [X, Y] = meshgrid(linspace(-1, 1, W), linspace(-1, 1, H));
    vig = 1.0 - 0.14 * (X.^2 + Y.^2);
    imgD = im2double(img) .* vig + 0.012 * randn(H, W, 3);
    img = im2uint8(min(max(imgD, 0), 1));
end
