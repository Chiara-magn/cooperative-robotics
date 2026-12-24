classdef Task_landing_altitude < Task
    properties
        feedbackGain = 0.5;
        targetAltitude = 0.0;
    end

    methods
        function updateReference(obj, robot)
            obj.xdotbar = obj.feedbackGain * (obj.targetAltitude - robot.altitude);
        end

        function updateJacobian(obj, robot)
            R = robot.wTv(1:3,1:3);
            obj.J = [zeros(1,7), R(3,:), zeros(1,3)];
        end

        function updateActivation(obj, robot)
            obj.A = 1.0;
        end
    end
end