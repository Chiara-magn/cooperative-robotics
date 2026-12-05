classdef TaskMinAltitude < Task
    %TASKMINALTITUDE Keeps one Panda tool above a minimum height from the table.
    properties
        robot                    % PandaArm controllato
        armID = ""               % "left" o "right"
        feedbackGain = 2.0       % guadagno [1/s]
        minAltitude = 0.15       % altezza minima dal tavolo [m]
        activationBand = 0.05    % fascia di transizione sopra la soglia [m]
    end
    methods
        function obj = TaskMinAltitude(robot, armID, taskName)
            obj.robot = robot;
            obj.armID = string(armID);
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            z = obj.robot.wTt(3,4);
            obj.xdotbar = obj.feedbackGain*((obj.minAltitude + obj.activationBand) - z);
        end

        % function updateReference(obj)
        %     z = obj.robot.wTt(3,4);
        %     if z < obj.minAltitude
        %         obj.xdotbar = obj.feedbackGain*(obj.minAltitude - z);
        %     else
        %         obj.xdotbar = 0;
        %     end
        % end
        
        function updateJacobian(obj)
            Jz = obj.robot.wJt(6,:);          % velocità lineare lungo z
            if obj.armID == "left"
                obj.J = [Jz zeros(1,7)];
            else
                obj.J = [zeros(1,7) Jz];
            end
        end
        function updateActivation(obj)
            z = obj.robot.wTt(3,4);
            if z < obj.minAltitude
                obj.A = 1.0;
            elseif z < obj.minAltitude + obj.activationBand
                obj.A = 1 - (z - obj.minAltitude)/obj.activationBand;
            else
                obj.A = 0.0;
            end
        end
    end
end