classdef TaskJointLimits < Task
    %TASKJOINTLIMITS Keeps the joints of one Panda arm inside their limits.
    properties
        robot
        armID = ""
        feedbackGain = 2.0
        activationBand = 0.1
    end
    methods
        function obj = TaskJointLimits(robot, armID, taskName)
            obj.robot = robot;
            obj.armID = string(armID);
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            q    = obj.robot.q(:);
            qmin = obj.robot.jlmin(:);
            qmax = obj.robot.jlmax(:);
            tgtLow  = qmin + 2*obj.activationBand;   % primo punto con attivazione 0
            tgtHigh = qmax - 2*obj.activationBand;
            obj.xdotbar = zeros(7,1);
            low  = q < tgtLow;
            high = q > tgtHigh;
            obj.xdotbar(low)  = obj.feedbackGain*(tgtLow(low)  - q(low));
            obj.xdotbar(high) = obj.feedbackGain*(tgtHigh(high) - q(high));
        end

        % function updateReference(obj)
        %     q = obj.robot.q(:);
        %     qmin = obj.robot.jlmin(:);
        %     qmax = obj.robot.jlmax(:);
        %     obj.xdotbar = zeros(7,1);
        %     for i = 1:7
        %         if q(i) < qmin(i) + obj.activationBand
        %             obj.xdotbar(i) = obj.feedbackGain*((qmin(i) + obj.activationBand) - q(i));
        %         elseif q(i) > qmax(i) - obj.activationBand
        %             obj.xdotbar(i) = obj.feedbackGain*((qmax(i) - obj.activationBand) - q(i));
        %         end
        %     end
        % end

        function updateJacobian(obj)
            if obj.armID == "left"
                obj.J = [eye(7) zeros(7,7)];
            else
                obj.J = [zeros(7,7) eye(7)];
            end
        end
        function updateActivation(obj)
            q = obj.robot.q(:);
            qmin = obj.robot.jlmin(:);
            qmax = obj.robot.jlmax(:);
            a = zeros(7,1);
            for i = 1:7
                if q(i) <= qmin(i) + obj.activationBand
                    a(i) = 1;
                elseif q(i) < qmin(i) + 2*obj.activationBand
                    a(i) = (qmin(i) + 2*obj.activationBand - q(i))/obj.activationBand;
                elseif q(i) >= qmax(i) - obj.activationBand
                    a(i) = 1;
                elseif q(i) > qmax(i) - 2*obj.activationBand
                    a(i) = (q(i) - (qmax(i) - 2*obj.activationBand))/obj.activationBand;
                end
            end
            obj.A = diag(a);
        end
    end
end