classdef conveyor_camera_source < matlab.System
    % conveyor_camera_source
    % Closed-Loop 96x96 RGB Overhead Industrial Conveyor Camera for Simulink.
    %
    % Physically coupled to the Simscape Conveyor Belt Velocity (m/s):
    %   - Integrates physical belt velocity each frame (15 FPS) so when the
    %     closed-loop E-Stop halts the DC conveyor motor, the belt cleats and
    %     objects freeze stationary right under the live camera lens!
    %   - Renders the exact 96x96 RGB visual domain used to train the Edge
    %     Impulse FOMO model (defect_part, foreign_object, good_part) and
    %     outputs a [9216 x 1] row-major 0xRRGGBB packed float frame ready
    %     for direct wiring into EI_Model.
    %   - 100% Fixed-Size & Code-Generation / CGXE / Embedded Coder ready.

    properties (Nontunable)
        % Camera frame rate in Hz
        FrameRateHz (1,1) double {mustBePositive} = 15
        % Nominal belt linear speed in m/s corresponding to 2.8 px/frame
        NominalBeltSpeedMps (1,1) double {mustBePositive} = 0.85
    end

    properties (DiscreteState)
        BeltPosPx
        FrameIdx
        RngState
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.BeltPosPx = 0.0;
            obj.FrameIdx  = int32(0);
            obj.RngState  = uint32(20261217);
        end

        function resetImpl(obj)
            obj.BeltPosPx = 0.0;
            obj.FrameIdx  = int32(0);
            obj.RngState  = uint32(20261217);
        end

        function [packedFrame, gtClassId] = stepImpl(obj, modeCmd, beltSpeedMps)
            H = 96;
            W = 96;

            % Advance physical belt position proportional to real Simscape belt speed
            vSafe = max(0.0, min(2.5, double(beltSpeedMps)));
            % At t = 0 before motor spins up, allow tiny initial feed or follow motor inertia
            pxStep = (vSafe / obj.NominalBeltSpeedMps) * 2.80;
            obj.BeltPosPx = obj.BeltPosPx + pxStep;
            obj.FrameIdx  = obj.FrameIdx + int32(1);

            phase = obj.BeltPosPx;
            mode  = round(double(modeCmd));

            % 1. Render dark charcoal rubber conveyor belt + cleats + stainless guide rails
            imgR = zeros(H, W);
            imgG = zeros(H, W);
            imgB = zeros(H, W);

            sState = obj.RngState;
            for r = 1:H
                isRail = (r <= 11) || (r >= H - 10);
                isEdge = (r == 12) || (r == H - 11);
                railBase = 0.52 + 0.12 * cos(2.0 * pi * double(r) / 11.0);
                vigY = (2.0 * (double(r) - 1.0) / double(H - 1) - 1.0);

                for c = 1:W
                    % Fast deterministic LCG pseudo-noise in [-0.012, +0.012]
                    sState = bitand(uint32(1664525) * sState + uint32(1013904223), uint32(4294967295));
                    nVal = (double(sState) / 4294967295.0 - 0.5) * 0.024;

                    if isRail
                        val = railBase + nVal;
                        rr = val; gg = val; bb = val;
                    else
                        baseG = 0.20 + 0.025 * sin(2.0 * pi * (double(c) - phase) / 16.0) + nVal;
                        cleat = abs(mod(double(c) - phase, 24.0) - 12.0) < 1.3;
                        if cleat
                            baseG = baseG + 0.07;
                        end
                        rr = baseG;
                        gg = baseG * 1.02;
                        bb = baseG * 1.06;
                        if isEdge
                            rr = rr + 0.25;
                            gg = gg + 0.20;
                        end
                    end

                    vigX = (2.0 * (double(c) - 1.0) / double(W - 1) - 1.0);
                    vig  = 1.0 - 0.14 * (vigX * vigX + vigY * vigY);
                    imgR(r, c) = rr * vig;
                    imgG(r, c) = gg * vig;
                    imgB(r, c) = bb * vig;
                end
            end
            obj.RngState = sState;

            % 2. Place physical industrial parts along cyclic belt stations (spacing = 98 px)
            %    Alphabetical Edge Impulse Class IDs:
            %      1 = defect_part
            %      2 = foreign_object
            %      3 = good_part
            gtClassId = 0.0;
            spacing = 98.0;

            if mode ~= 4 % mode 4 = Empty Conveyor Belt test
                % Check the stations nearest the [1..96] camera window
                stCenter = floor(phase / spacing);
                for stOffset = -1:2
                    stIdx = stCenter + stOffset;
                    % Object enters from left (cx ~ 18 at t=0 for stIdx=0) and moves right (+cx)
                    cx = phase - double(stIdx) * spacing + 18.0;
                    if (cx + 15.0 >= 1.0) && (cx - 15.0 <= double(W))
                        [clsId, cy, rad, ang] = selectStationObject(stIdx, mode);
                        if clsId > 0
                            [imgR, imgG, imgB] = drawPartOnBelt(imgR, imgG, imgB, clsId, cx, cy, rad, ang);
                            % Report ground-truth class when object is inside FOMO active belt FOV [10..88]
                            if cx >= 10.0 && cx <= 88.0
                                if gtClassId == 0.0 || clsId == 2 || (clsId == 1 && gtClassId == 3)
                                    gtClassId = double(clsId);
                                end
                            end
                        end
                    end
                end
            end

            % 3. Pack H x W RGB into row-major [9216 x 1] 0xRRGGBB float values
            packedFrame = zeros(H * W, 1);
            outIdx = 1;
            for r = 1:H
                for c = 1:W
                    uR = uint32(min(255.0, max(0.0, round(imgR(r, c) * 255.0))));
                    uG = uint32(min(255.0, max(0.0, round(imgG(r, c) * 255.0))));
                    uB = uint32(min(255.0, max(0.0, round(imgB(r, c) * 255.0))));
                    rgb24 = bitor(bitor(bitshift(uR, 16), bitshift(uG, 8)), uB);
                    packedFrame(outIdx) = double(rgb24);
                    outIdx = outIdx + 1;
                end
            end
        end

        function num = getNumInputsImpl(~)
            num = 2;
        end

        function num = getNumOutputsImpl(~)
            num = 2;
        end

        function [sz1, sz2] = getOutputSizeImpl(~)
            sz1 = [9216, 1];
            sz2 = [1, 1];
        end

        function [dt1, dt2] = getOutputDataTypeImpl(~)
            dt1 = 'double';
            dt2 = 'double';
        end

        function [cp1, cp2] = isOutputComplexImpl(~)
            cp1 = false;
            cp2 = false;
        end

        function [fs1, fs2] = isOutputFixedSizeImpl(~)
            fs1 = true;
            fs2 = true;
        end

        function [sz, dt, cp] = getDiscreteStateSpecificationImpl(~, name)
            cp = false;
            switch name
                case 'BeltPosPx'
                    sz = [1, 1]; dt = 'double';
                case 'FrameIdx'
                    sz = [1, 1]; dt = 'int32';
                case 'RngState'
                    sz = [1, 1]; dt = 'uint32';
                otherwise
                    sz = [1, 1]; dt = 'double';
            end
        end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', ...
                'SampleTime', 1.0 / obj.FrameRateHz);
        end

        function [n1, n2] = getInputNamesImpl(~)
            n1 = 'Mode_Cmd';
            n2 = 'Belt_Speed_mps';
        end

        function [n1, n2] = getOutputNamesImpl(~)
            n1 = 'RGB_96x96_Frame';
            n2 = 'GT_Class';
        end

        function icon = getIconImpl(obj)
            icon = sprintf('Overhead Conveyor\nRGB Camera (96x96)\n%g FPS | 0xRRGGBB', obj.FrameRateHz);
        end
    end
end

function [clsId, cy, rad, ang] = selectStationObject(stIdx, mode)
    % Deterministic industrial part schedule:
    %   clsId: 1 = defect_part, 2 = foreign_object, 3 = good_part, 0 = empty gap
    k = mod(round(stIdx), 8);
    if k < 0, k = k + 8; end

    lanes = [48.0, 35.0, 56.0, 44.0, 60.0, 47.0, 38.0, 52.0];
    angs  = [0.00, 0.16, -0.18, 0.55, 0.12, 0.68, -0.22, 0.40];
    cy  = lanes(k + 1);
    rad = 11.0;
    ang = angs(k + 1);

    if mode == 1
        % Continuous Good Parts
        clsId = 3;
    elseif mode == 2
        % Continuous Defective Parts
        clsId = 1;
    elseif mode == 3
        % Continuous Foreign Debris Bolts
        clsId = 2;
    elseif mode == 4
        clsId = 0;
    else
        % Mode 0: Auto Production Stream (Good -> Good -> Defect -> Good -> Empty -> Foreign -> Good -> Defect)
        sched = [3, 3, 1, 3, 0, 2, 3, 1];
        clsId = sched(k + 1);
    end
end

function [imgR, imgG, imgB] = drawPartOnBelt(imgR, imgG, imgB, clsId, cx, cy, rad, ang)
    [H, W] = size(imgR);
    cMin = max(1, floor(cx - rad - 4));
    cMax = min(W, ceil(cx + rad + 5));
    rMin = max(1, floor(cy - rad - 4));
    rMax = min(H, ceil(cy + rad + 5));

    ca = cos(ang);
    sa = sin(ang);

    for r = rMin:rMax
        dy = double(r) - cy;
        for c = cMin:cMax
            dx = double(c) - cx;
            dist = sqrt(dx * dx + dy * dy);

            % Soft 3D offset drop shadow
            shDist = sqrt((dx - 2.2)^2 + (dy - 2.2)^2);
            if shDist <= (rad + 1.5)
                imgR(r, c) = imgR(r, c) * 0.55;
                imgG(r, c) = imgG(r, c) * 0.55;
                imgB(r, c) = imgB(r, c) * 0.55;
            end

            if clsId == 3
                % good_part: Machined green-teal anodized gear housing with metallic rim & bore
                if dist < rad * 0.36
                    imgR(r, c) = 0.10;
                    imgG(r, c) = 0.12;
                    imgB(r, c) = 0.14;
                elseif dist <= rad
                    if abs(dist - rad + 1.0) < 1.1
                        imgR(r, c) = 0.45;
                        imgG(r, c) = 0.96;
                        imgB(r, c) = 0.82;
                    else
                        bevel = 0.78 + 0.25 * (-(dx + dy) / max(rad * 1.4, 1.0));
                        imgR(r, c) = 0.10 * bevel;
                        imgG(r, c) = 0.76 * bevel;
                        imgB(r, c) = 0.58 * bevel;
                    end
                end
            elseif clsId == 1
                % defect_part: Cracked/overheated red-orange block with diagonal dark fracture
                rx =  dx * ca + dy * sa;
                ry = -dx * sa + dy * ca;
                if (abs(rx) <= rad * 0.92) && (abs(ry) <= rad * 0.92) && ((rx*rx + ry*ry) <= (rad * 1.22)^2)
                    if abs(ry - 0.35 * rx - 1.2 * sin(rx * 0.7)) < 1.5
                        imgR(r, c) = 0.08;
                        imgG(r, c) = 0.05;
                        imgB(r, c) = 0.05;
                    else
                        heatGrad = exp(-(dist * dist) / (2.0 * (rad * 0.7)^2));
                        imgR(r, c) = 0.78 + 0.20 * heatGrad;
                        imgG(r, c) = 0.22 + 0.15 * (1.0 - heatGrad);
                        imgB(r, c) = 0.12;
                    end
                end
            elseif clsId == 2
                % foreign_object: High-vis yellow-brass threaded hex bolt debris
                rx =  dx * ca + dy * sa;
                ry = -dx * sa + dy * ca;
                inShaft = (abs(rx) <= rad * 1.05) && (abs(ry) <= rad * 0.30);
                inHead  = (abs(rx + rad * 0.75) <= rad * 0.42) && (abs(ry) <= rad * 0.58);
                if inShaft || inHead
                    if inShaft && (mod(round(rx + 50.0), 3) == 0)
                        imgR(r, c) = 0.65;
                        imgG(r, c) = 0.52;
                        imgB(r, c) = 0.14;
                    else
                        spec = 0.85 + 0.15 * cos(ry * 0.9);
                        imgR(r, c) = 0.95 * spec;
                        imgG(r, c) = 0.82 * spec;
                        imgB(r, c) = 0.14;
                    end
                end
            end
        end
    end
end
