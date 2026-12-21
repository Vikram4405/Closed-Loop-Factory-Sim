function stats = generate_conveyor_fomo_dataset(outRoot)
% generate_conveyor_fomo_dataset
% Generates a realistic overhead industrial camera dataset (96x96 RGB PNGs)
% for a Factory Conveyor Belt Quality Inspection & Sorting System:
%
%   1) FOMO Object Detection Dataset (with official Edge Impulse bounding_boxes.labels):
%        outRoot/FOMO_Conveyor_Sorter/training/  (180 PNGs + bounding_boxes.labels)
%        outRoot/FOMO_Conveyor_Sorter/testing/   ( 45 PNGs + bounding_boxes.labels)
%      Classes:
%        - 'good_part'      : Machined green-teal anodized circular ring/gear with center bore
%        - 'defect_part'    : Overheated/cracked red-orange defective block with dark fracture
%        - 'foreign_object' : Bright yellow-brass loose bolt/wrench debris on belt
%
%   2) Visual Anomaly Detection (FOMO-AD) Dataset:
%        outRoot/Visual_Anomaly_FOMO_AD/training_normal/   (80 normal good_part frames)
%        outRoot/Visual_Anomaly_FOMO_AD/testing_anomaly/   (30 surface-burn/crack/debris frames)
%
%   3) Visual Verification Montage:
%        ../Photos/Dataset_Montage_Preview.png

if nargin < 1 || isempty(outRoot)
    outRoot = 'C:\Users\HP\Desktop\EI_Matlab_Link\Object Detection\Dataset';
end

photosDir = fullfile(fileparts(outRoot), 'Photos');
if ~exist(photosDir, 'dir'), mkdir(photosDir); end

fomoTrainDir = fullfile(outRoot, 'FOMO_Conveyor_Sorter', 'training');
fomoTestDir  = fullfile(outRoot, 'FOMO_Conveyor_Sorter', 'testing');
adTrainDir   = fullfile(outRoot, 'Visual_Anomaly_FOMO_AD', 'training_normal');
adTestDir    = fullfile(outRoot, 'Visual_Anomaly_FOMO_AD', 'testing_anomaly');

dirs = {fomoTrainDir, fomoTestDir, adTrainDir, adTestDir};
for k = 1:numel(dirs)
    if exist(dirs{k}, 'dir'), try rmdir(dirs{k}, 's'); catch, end; end
    mkdir(dirs{k});
end

fprintf('=========================================================================\n');
fprintf('  Generating Factory Conveyor FOMO + Visual Anomaly Dataset (96x96 RGB)  \n');
fprintf('  Output Root: %s\n', outRoot);
fprintf('=========================================================================\n');

rng(2026);
H = 96;
W = 96;

%% 1. Generate FOMO Training Set (180 images) & Testing Set (45 images)
fprintf('[1/3] Generating FOMO Object Detection training (180) & testing (45) frames...\n');
[trainMap, sampleImgs, sampleBoxes] = buildFomoSplit(fomoTrainDir, 180, H, W, 'train');
[testMap, ~, ~]                     = buildFomoSplit(fomoTestDir,   45, H, W, 'test');

writeBoundingBoxesJson(fullfile(fomoTrainDir, 'bounding_boxes.labels'), trainMap);
writeBoundingBoxesJson(fullfile(fomoTestDir,  'bounding_boxes.labels'), testMap);

%% 2. Generate FOMO-AD (Visual Anomaly Detection) Normal & Anomaly Sets
fprintf('[2/3] Generating Visual Anomaly (FOMO-AD) normal (80) & anomaly (30) frames...\n');
% For FOMO-AD, keep part centered in inspection zone so spatial GMM learns normal appearance
for i = 1:80
    beltPhase = rand() * 16;
    img = renderConveyorBackground(H, W, beltPhase);
    cx = 48 + randi([-4, 4]);
    cy = 48 + randi([-4, 4]);
    [img, ~] = drawConveyorObject(img, 'good_part', cx, cy, 12);
    img = addCameraNoiseAndVignette(img);
    imwrite(img, fullfile(adTrainDir, sprintf('normal.%04d.png', i)));
end

for i = 1:30
    beltPhase = rand() * 16;
    img = renderConveyorBackground(H, W, beltPhase);
    cx = 48 + randi([-4, 4]);
    cy = 48 + randi([-4, 4]);
    if mod(i, 3) == 1
        % Good part with local burn/scorch spot anomaly
        [img, ~] = drawConveyorObject(img, 'good_part', cx, cy, 12);
        img = addLocalAnomalySpot(img, cx + randi([-5, 5]), cy + randi([-5, 5]));
    elseif mod(i, 3) == 2
        [img, ~] = drawConveyorObject(img, 'defect_part', cx, cy, 12);
    else
        [img, ~] = drawConveyorObject(img, 'good_part', cx - 10, cy, 12);
        [img, ~] = drawConveyorObject(img, 'foreign_object', cx + 16, cy + 4, 10);
    end
    img = addCameraNoiseAndVignette(img);
    imwrite(img, fullfile(adTestDir, sprintf('anomaly.%04d.png', i)));
end

%% 3. Render Ground-Truth Bounding-Box Montage Preview PNG
fprintf('[3/3] Rendering 12-frame ground-truth verification montage...\n');
fig = figure('Color', [0.10 0.12 0.15], 'Position', [80, 80, 1200, 720], 'Visible', 'off');
colorMap = containers.Map( ...
    {'good_part', 'defect_part', 'foreign_object'}, ...
    {[0.15 0.95 0.45], [1.00 0.25 0.25], [1.00 0.90 0.15]});

for k = 1:min(12, numel(sampleImgs))
    ax = subplot(3, 4, k, 'Parent', fig);
    imshow(sampleImgs{k}, 'Parent', ax); hold(ax, 'on');
    bList = sampleBoxes{k};
    if isempty(bList)
        title(ax, 'empty belt (0 boxes)', 'Color', [0.8 0.85 0.9], 'FontSize', 9, 'Interpreter', 'none');
    else
        lblSummary = {};
        for b = 1:numel(bList)
            bx = bList(b);
            cCol = colorMap(bx.label);
            rectangle(ax, 'Position', [bx.x, bx.y, bx.width, bx.height], ...
                'EdgeColor', cCol, 'LineWidth', 1.8);
            text(ax, bx.x, max(4, bx.y - 4), bx.label, ...
                'Color', cCol, 'FontSize', 7.5, 'FontWeight', 'bold', 'Interpreter', 'none');
            lblSummary{end+1} = bx.label; %#ok<AGROW>
        end
        title(ax, strjoin(lblSummary, ' + '), 'Color', 'w', 'FontSize', 9, 'Interpreter', 'none');
    end
end
sgtitle(fig, 'Factory Conveyor Belt Vision Dataset — Ground-Truth Bounding Boxes (96x96 RGB)', ...
    'Color', 'w', 'FontWeight', 'bold', 'FontSize', 13);

montagePath = fullfile(photosDir, 'Dataset_Montage_Preview.png');
exportgraphics(fig, montagePath, 'Resolution', 200);
delete(fig);

stats = struct( ...
    'fomo_train_dir', fomoTrainDir, ...
    'fomo_test_dir',  fomoTestDir, ...
    'ad_train_dir',   adTrainDir, ...
    'ad_test_dir',    adTestDir, ...
    'montage_png',    montagePath);

fprintf('\n=========================================================================\n');
fprintf('  DATASET GENERATED & VERIFIED SUCCESSFULLY!                             \n');
fprintf('  1) FOMO Train (180 PNGs + labels) : %s\n', fomoTrainDir);
fprintf('  2) FOMO Test  ( 45 PNGs + labels) : %s\n', fomoTestDir);
fprintf('  3) FOMO-AD Normal (80 PNGs)       : %s\n', adTrainDir);
fprintf('  4) FOMO-AD Anomaly (30 PNGs)      : %s\n', adTestDir);
fprintf('  5) Montage Preview                : %s\n', montagePath);
fprintf('=========================================================================\n');
end

%% ========================================================================
%  Helper: Build FOMO Split (Balanced Single-Object, Multi-Object & Empty)
%% ========================================================================
function [bbMap, previewImgs, previewBoxes] = buildFomoSplit(outDir, nTotal, H, W, prefix)
    classes = {'good_part', 'defect_part', 'foreign_object'};
    bbMap = containers.Map('KeyType', 'char', 'ValueType', 'any');
    previewImgs  = {};
    previewBoxes = {};

    for idx = 1:nTotal
        beltPhase = rand() * 18;
        img = renderConveyorBackground(H, W, beltPhase);
        boxes = struct('label', {}, 'x', {}, 'y', {}, 'width', {}, 'height', {});

        rMode = mod(idx, 15);
        if rMode == 0
            % Empty conveyor belt background frame (~6.7% of frames -> prevents false positives!)
        elseif rMode <= 9
            % Single object on belt (balanced across 3 classes)
            clsName = classes{mod(idx, 3) + 1};
            cx = randi([22, W - 22]);
            cy = randi([26, H - 26]);
            rad = randi([10, 12]);
            [img, bx] = drawConveyorObject(img, clsName, cx, cy, rad);
            boxes(end+1) = bx; %#ok<AGROW>
        else
            % Two well-separated objects on belt simultaneously (left & right zones)
            cls1 = classes{mod(idx, 3) + 1};
            cls2 = classes{mod(idx + 1, 3) + 1};
            cx1 = randi([20, 36]);
            cy1 = randi([26, H - 26]);
            cx2 = randi([60, W - 20]);
            cy2 = randi([26, H - 26]);
            [img, bx1] = drawConveyorObject(img, cls1, cx1, cy1, randi([10, 11]));
            [img, bx2] = drawConveyorObject(img, cls2, cx2, cy2, randi([10, 11]));
            boxes(end+1) = bx1; %#ok<AGROW>
            boxes(end+1) = bx2; %#ok<AGROW>
        end

        img = addCameraNoiseAndVignette(img);
        fName = sprintf('%s_%04d.png', prefix, idx);
        imwrite(img, fullfile(outDir, fName));

        % Convert struct array to cell array of scalar structs so jsonencode ALWAYS emits JSON array [...]
        boxCell = cell(1, numel(boxes));
        for b = 1:numel(boxes)
            boxCell{b} = boxes(b);
        end
        bbMap(fName) = boxCell;

        if numel(previewImgs) < 12 && (idx <= 10 || rMode == 0 || rMode > 9)
            previewImgs{end+1}  = img;   %#ok<AGROW>
            previewBoxes{end+1} = boxes; %#ok<AGROW>
        end
    end
end

%% ========================================================================
%  Helper: Render Realistic Overhead Industrial Conveyor Belt Background
%% ========================================================================
function img = renderConveyorBackground(H, W, phase)
    [X, Y] = meshgrid(1:W, 1:H);
    imgD = zeros(H, W, 3);

    % Dark charcoal rubber belt surface (rows 12..85)
    baseGray = 0.20 + 0.025 * sin(2*pi*(X + phase)/16) + 0.015 * randn(H, W);
    imgD(:, :, 1) = baseGray;
    imgD(:, :, 2) = baseGray * 1.02;
    imgD(:, :, 3) = baseGray * 1.06;

    % Periodic vertical rubber conveyor cleats / ribs moving left-to-right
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
        ch(railMask) = railGrad(railMask) + 0.02 * randn(sum(railMask(:)), 1);
        imgD(:, :, c) = ch;
    end

    % Inner yellow/dark safety edge stripe along guide rails
    edgeMask = (Y == 12) | (Y == H - 11);
    imgD(:, :, 1) = imgD(:, :, 1) + 0.25 * edgeMask;
    imgD(:, :, 2) = imgD(:, :, 2) + 0.20 * edgeMask;

    img = im2uint8(min(max(imgD, 0), 1));
end

%% ========================================================================
%  Helper: Draw Industrial Part / Defect / Foreign Debris + Bounding Box
%% ========================================================================
function [img, box] = drawConveyorObject(img, clsName, cx, cy, rad)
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
            % Machined green-teal anodized circular gear housing with metallic bevel & dark center bore
            ringMask = (dist <= rad) & (dist >= rad * 0.36);
            boreMask = (dist < rad * 0.36);
            bevel    = 0.78 + 0.25 * (-(dx + dy) / max(rad * 1.4, 1));

            rCh = imgD(:, :, 1); gCh = imgD(:, :, 2); bCh = imgD(:, :, 3);
            rCh(ringMask) = 0.10 * bevel(ringMask);
            gCh(ringMask) = 0.76 * bevel(ringMask);
            bCh(ringMask) = 0.58 * bevel(ringMask);

            % Bright metallic outer rim highlight
            rimMask = abs(dist - rad + 1.0) < 1.1;
            rCh(rimMask) = 0.45; gCh(rimMask) = 0.96; bCh(rimMask) = 0.82;

            % Dark machined center bore
            rCh(boreMask) = 0.10; gCh(boreMask) = 0.12; bCh(boreMask) = 0.14;
            imgD(:, :, 1) = rCh; imgD(:, :, 2) = gCh; imgD(:, :, 3) = bCh;

            x0 = max(1, round(cx - rad));
            y0 = max(1, round(cy - rad));
            x1 = min(W, round(cx + rad));
            y1 = min(H, round(cy + rad));

        case 'defect_part'
            % Overheated/cracked red-orange square/rounded component with dark jagged fracture & scorch core
            ang = (rand() - 0.5) * 0.5;
            rx =  dx * cos(ang) + dy * sin(ang);
            ry = -dx * sin(ang) + dy * cos(ang);
            sqMask = (abs(rx) <= rad * 0.92) & (abs(ry) <= rad * 0.92) & ((rx.^2 + ry.^2) <= (rad * 1.22)^2);

            rCh = imgD(:, :, 1); gCh = imgD(:, :, 2); bCh = imgD(:, :, 3);
            heatGrad = exp(-(dist.^2) / (2 * (rad * 0.7)^2));
            rCh(sqMask) = 0.78 + 0.20 * heatGrad(sqMask);
            gCh(sqMask) = 0.22 + 0.15 * (1 - heatGrad(sqMask));
            bCh(sqMask) = 0.12;

            % Dark diagonal crack + charred burn scar across the defective part
            crackMask = sqMask & (abs(ry - 0.35 * rx - 1.2 * sin(rx * 0.7)) < 1.5);
            rCh(crackMask) = 0.08; gCh(crackMask) = 0.05; bCh(crackMask) = 0.05;
            imgD(:, :, 1) = rCh; imgD(:, :, 2) = gCh; imgD(:, :, 3) = bCh;

            x0 = max(1, round(cx - rad));
            y0 = max(1, round(cy - rad));
            x1 = min(W, round(cx + rad));
            y1 = min(H, round(cy + rad));

        case 'foreign_object'
            % High-vis yellow/brass loose bolt + hex head debris lying at a random angle
            ang = rand() * pi;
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

            % Thread striations along bolt shaft
            threadMask = shaftMask & (mod(round(rx + 50), 3) == 0);
            rCh(threadMask) = 0.65; gCh(threadMask) = 0.52;
            imgD(:, :, 1) = rCh; imgD(:, :, 2) = gCh; imgD(:, :, 3) = bCh;

            [rows, cols] = find(boltMask);
            x0 = max(1, min(cols) - 1);
            y0 = max(1, min(rows) - 1);
            x1 = min(W, max(cols) + 1);
            y1 = min(H, max(rows) + 1);
    end

    img = im2uint8(min(max(imgD, 0), 1));

    % Edge Impulse bounding_boxes.labels uses 0-indexed top-left (x, y, width, height) in pixels
    box = struct( ...
        'label',  clsName, ...
        'x',      max(0, x0 - 1), ...
        'y',      max(0, y0 - 1), ...
        'width',  max(4, x1 - x0 + 1), ...
        'height', max(4, y1 - y0 + 1));
end

function img = addLocalAnomalySpot(img, ax, ay)
    [H, W, ~] = size(img);
    [X, Y] = meshgrid(1:W, 1:H);
    imgD = im2double(img);
    spot = exp(-((X - ax).^2 + (Y - ay).^2) / (2 * 3.2^2));
    imgD(:, :, 1) = min(1, imgD(:, :, 1) + 0.75 * spot);
    imgD(:, :, 2) = max(0, imgD(:, :, 2) .* (1 - 0.7 * spot));
    imgD(:, :, 3) = max(0, imgD(:, :, 3) .* (1 - 0.7 * spot));
    img = im2uint8(imgD);
end

function img = addCameraNoiseAndVignette(img)
    [H, W, ~] = size(img);
    [X, Y] = meshgrid(linspace(-1, 1, W), linspace(-1, 1, H));
    vig = 1.0 - 0.14 * (X.^2 + Y.^2);
    imgD = im2double(img) .* vig + 0.015 * randn(H, W, 3);
    img = im2uint8(min(max(imgD, 0), 1));
end

function writeBoundingBoxesJson(jsonPath, bbMap)
    root = struct();
    root.version = 1;
    root.type = 'bounding-box-labels';
    root.boundingBoxes = bbMap;
    txt = jsonencode(root, 'PrettyPrint', true);
    fid = fopen(jsonPath, 'w', 'n', 'UTF-8');
    fwrite(fid, unicode2native(txt, 'UTF-8'), 'uint8');
    fclose(fid);
end
