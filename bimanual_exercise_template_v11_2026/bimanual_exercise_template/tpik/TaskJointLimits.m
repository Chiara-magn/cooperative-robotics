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
            d    = obj.activationBand;
            obj.xdotbar = zeros(7,1);
            for i = 1:7
                if q(i) < qmin(i) + d
                    obj.xdotbar(i) = obj.feedbackGain*(qmin(i) + d - q(i));
                elseif q(i) > qmax(i) - d
                    obj.xdotbar(i) = obj.feedbackGain*(qmax(i) - d - q(i));
                end
            end
        end

        function updateJacobian(obj)
            if obj.armID == "left"
                obj.J = [eye(7) zeros(7,7)];
            else
                obj.J = [zeros(7,7) eye(7)];
            end
        end

        function updateActivation(obj)
            q    = obj.robot.q(:);
            qmin = obj.robot.jlmin(:);
            qmax = obj.robot.jlmax(:);
            d    = obj.activationBand;
            a = zeros(7,1);
            for i = 1:7
                if q(i) <= qmin(i)                      % oltre il limite inferiore
                    a(i) = 1;
                elseif q(i) < qmin(i) + d               % rampa vicino al limite inferiore
                    a(i) = (qmin(i) + d - q(i))/d;
                elseif q(i) >= qmax(i)                  % oltre il limite superiore
                    a(i) = 1;
                elseif q(i) > qmax(i) - d               % rampa vicino al limite superiore
                    a(i) = (q(i) - (qmax(i) - d))/d;
                end                                      % altrimenti a(i) = 0
            end
            obj.A = diag(a);
        end

    end
end