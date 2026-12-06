classdef Task_min_altitude < Task
        properties
        feedbackGain = 2.0;
        thresholdAltitude = 2.0;   % soglia minima [m]
        transitionBand = 1.0;      % banda di transizione [m]
    end
    
    methods
        function updateReference(obj, robot)
            z = robot.altitude;
            obj.xdotbar = obj.feedbackGain * ((obj.thresholdAltitude + obj.transitionBand) - z);
        end
    
        function updateJacobian(obj, robot)
            R = robot.wTv(1:3,1:3);
            obj.J = [zeros(1,7), R(3,:), zeros(1,3)];
        end
    
        function updateActivation(obj, robot)
            z = robot.altitude;
            if z < obj.thresholdAltitude
                obj.A = 1.0;
            elseif z < obj.thresholdAltitude + obj.transitionBand
                obj.A = 1 - (z - obj.thresholdAltitude)/obj.transitionBand;
            else
                obj.A = 0.0;
            end
        end
    end
end