classdef conveyor_sorter_controller < matlab.System
    % conveyor_sorter_controller
    % Closed-Loop Industrial PLC & Safety Actuator Controller driven by
    % Edge Impulse FOMO + Linear Tracking outputs (EI_Model).
    %
    % Alphabetical Edge Impulse Categories:
    %   Class_ID == 1 ('defect_part')    -> Fire Pneumatic Diverter Arm #1 (45 N -> 120 mm Reject Bin)
    %   Class_ID == 2 ('foreign_object') -> Emergency Belt Stop (0 V Motor Bus + Brake & Strobe Alarm)
    %   Class_ID == 3 ('good_part')      -> Pass Gate Open (24 V Motor Bus -> 0.85 m/s Main Conveyor)
    %   Class_ID == 0 (Empty Belt)       -> Keep Main Conveyor Running (24 V), Diverter Retracted (0 N)

    properties (Nontunable)
        % Controller sample rate in Hz (matches 15 FPS camera)
        SampleRateHz (1,1) double {mustBePositive} = 15
        % Minimum FOMO confidence threshold to trigger actuation
        MinConfidence (1,1) double = 0.55
        % Nominal DC conveyor motor supply voltage (V)
        NominalMotorVolts (1,1) double = 24.0
        % Pneumatic diverter solenoid actuation force (N)
        DiverterActuationForceN (1,1) double = 45.0
    end

    properties (DiscreteState)
        DiverterHoldFrames
        EStopHoldFrames
        EStopCooldownFrames
        EStopLatched
        PrevActiveClass
        GoodCount
        DefectCount
        EStopCount
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.resetImpl();
        end

        function resetImpl(obj)
            obj.DiverterHoldFrames  = int32(0);
            obj.EStopHoldFrames     = int32(0);
            obj.EStopCooldownFrames = int32(0);
            obj.EStopLatched        = false;
            obj.PrevActiveClass     = int32(0);
            obj.GoodCount           = int32(0);
            obj.DefectCount         = int32(0);
            obj.EStopCount          = int32(0);
        end

        function [motorVolts, diverterForceN, eStopAlarm, countsVec] = stepImpl(obj, classId, confidence, scoresVec, autoClearEnable)
            cid  = int32(round(double(classId)));
            conf = double(confidence);
            autoClr = (double(autoClearEnable) >= 0.5);

            % Check multi-object priority from scoresVec ([defect_part; foreign_object; good_part])
            scDefect  = 0.0;
            scForeign = 0.0;
            scGood    = 0.0;
            if numel(scoresVec) >= 3
                scDefect  = double(scoresVec(1));
                scForeign = double(scoresVec(2));
                scGood    = double(scoresVec(3));
            end

            % Safety-first priority arbitration when 2 objects appear simultaneously:
            %   foreign_object (2) > defect_part (1) > good_part (3)
            effClass = int32(0);
            if scForeign >= obj.MinConfidence || (cid == int32(2) && conf >= obj.MinConfidence)
                effClass = int32(2);
            elseif scDefect >= obj.MinConfidence || (cid == int32(1) && conf >= obj.MinConfidence)
                effClass = int32(1);
            elseif scGood >= obj.MinConfidence || (cid == int32(3) && conf >= obj.MinConfidence)
                effClass = int32(3);
            end

            % Decrement active timers
            if obj.EStopCooldownFrames > int32(0)
                obj.EStopCooldownFrames = obj.EStopCooldownFrames - int32(1);
            end

            % 1. Handle Foreign Object Emergency Stop (Class 2)
            if effClass == int32(2) && ~obj.EStopLatched && obj.EStopCooldownFrames == int32(0)
                obj.EStopLatched    = true;
                obj.EStopHoldFrames = int32(20); % ~1.33 s halt before auto-clear option
                obj.EStopCount      = obj.EStopCount + int32(1);
            end

            if obj.EStopLatched
                if autoClr
                    if obj.EStopHoldFrames > int32(0)
                        obj.EStopHoldFrames = obj.EStopHoldFrames - int32(1);
                    else
                        % Simulated operator debris clearance acknowledged -> resume belt with 1-FOV cooldown
                        obj.EStopLatched        = false;
                        obj.EStopCooldownFrames = int32(36); % ~98 px travel so acknowledged bolt fully exits 96x96 FOV
                    end
                end
            end

            % 2. Handle Defective Part Pneumatic Diverter Arm #1 (Class 1)
            if ~obj.EStopLatched && effClass == int32(1)
                if obj.PrevActiveClass ~= int32(1)
                    obj.DefectCount = obj.DefectCount + int32(1);
                end
                obj.DiverterHoldFrames = int32(9); % Hold cylinder extended for 0.60 s sweep stroke
            elseif obj.DiverterHoldFrames > int32(0)
                obj.DiverterHoldFrames = obj.DiverterHoldFrames - int32(1);
            end

            % 3. Handle Good Machined Part Pass Counter (Class 3)
            if ~obj.EStopLatched && effClass == int32(3) && obj.PrevActiveClass ~= int32(3)
                obj.GoodCount = obj.GoodCount + int32(1);
            end

            obj.PrevActiveClass = effClass;

            % Compute physical actuator commands for Simscape plant
            if obj.EStopLatched
                motorVolts     = 0.0;
                diverterForceN = 0.0;
                eStopAlarm     = 1.0;
            else
                motorVolts     = obj.NominalMotorVolts;
                eStopAlarm     = 0.0;
                if obj.DiverterHoldFrames > int32(0)
                    diverterForceN = obj.DiverterActuationForceN;
                else
                    diverterForceN = 0.0;
                end
            end

            countsVec = [double(obj.GoodCount); double(obj.DefectCount); double(obj.EStopCount)];
        end

        function num = getNumInputsImpl(~)
            num = 4;
        end

        function num = getNumOutputsImpl(~)
            num = 4;
        end

        function [sz1, sz2, sz3, sz4] = getOutputSizeImpl(~)
            sz1 = [1, 1];
            sz2 = [1, 1];
            sz3 = [1, 1];
            sz4 = [3, 1];
        end

        function [dt1, dt2, dt3, dt4] = getOutputDataTypeImpl(~)
            dt1 = 'double';
            dt2 = 'double';
            dt3 = 'double';
            dt4 = 'double';
        end

        function [cp1, cp2, cp3, cp4] = isOutputComplexImpl(~)
            cp1 = false; cp2 = false; cp3 = false; cp4 = false;
        end

        function [fs1, fs2, fs3, fs4] = isOutputFixedSizeImpl(~)
            fs1 = true; fs2 = true; fs3 = true; fs4 = true;
        end

        function [sz, dt, cp] = getDiscreteStateSpecificationImpl(~, name)
            cp = false;
            sz = [1, 1];
            if strcmp(name, 'EStopLatched')
                dt = 'logical';
            else
                dt = 'int32';
            end
        end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', ...
                'SampleTime', 1.0 / obj.SampleRateHz);
        end

        function [n1, n2, n3, n4] = getInputNamesImpl(~)
            n1 = 'Class_ID';
            n2 = 'Confidence';
            n3 = 'Scores';
            n4 = 'Auto_Clear';
        end

        function [n1, n2, n3, n4] = getOutputNamesImpl(~)
            n1 = 'Motor_24V_Cmd';
            n2 = 'Diverter_Force_N';
            n3 = 'E_Stop_Alarm';
            n4 = 'Part_Counts';
        end

        function icon = getIconImpl(~)
            icon = sprintf('Closed-Loop PLC\nConveyor Sorter &\nSafety E-Stop');
        end
    end
end
