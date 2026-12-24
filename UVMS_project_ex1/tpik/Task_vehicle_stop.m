
classdef Task_vehicle_stop < Task

    methods
        function updateReference(obj, robot)
            % Vehicle velocity reference = zero
            obj.xdotbar = zeros(6,1);
        end

        function updateJacobian(obj, robot)
            % Select only the 6 vehicle velocity components.
            % Generalized velocity: [q_dot; v_nu]
            obj.J = [zeros(6,7), eye(6)];
        end

        function updateActivation(obj, robot)
            % Fully active task
            obj.A = eye(6);
        end
    end
end
