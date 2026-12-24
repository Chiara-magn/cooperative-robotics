classdef Task_vehicle_yaw < Task
    %TASK Abstract interface implemented by every task-priority objective.
    %
    % A concrete task maps the UVMS system velocity ydot to a task-space velocity through
    %
    %   xdot = J * ydot,       ydot = [q_dot; v_nu].
    %
    % Before each task-priority inversion, the task must update its desired reference rate xdotbar, Jacobian J and diagonal activation matrix A.
    % Activation values  vary from 0 (inactive) to 1 (fully active).
    %
    % Each task also owns the parameters used by the regularized inverse:
    %   - lambda requests the maximum damping for weak singular directions;
    %   - threshold defines the singular-value region where damping is active. Values above the threshold are left unregularized, while smaller values receive a smoothly increasing damping contribution;
    %   - gain weights the penalty on control directions already constrained by higher-priority tasks. A larger value reinforces priority preservation, but may also make the inverse more conservative.
    properties
        % xdotbar = [] % [m x 1] desired task-space velocity/reference rate.
        % J =        % [m x n] task Jacobian for ydot = [q_dot; v_nu].
        % A = []       % [m x m] diagonal task activation matrix, entries in [0,1].
        % Singular-value-oriented regularization parameters. The defaults reproduce the values originally used directly by ActionManager.
        Kp = 0.5
    end
    methods
        %UPDATEREFERENCE Update xdotbar from the current robot state/goal.
        function updateReference(obj, robot)
            % yaw of the goal frame, extracted from its rotation matrix
            yawGoal = atan2(robot.wTgv(2,1), robot.wTgv(1,1));
            yawError = yawGoal - robot.eta(6);
            % wrap the error in [-pi, pi] to rotate along the shortest way
            yawError = atan2(sin(yawError), cos(yawError));
            obj.xdotbar = obj.Kp * yawError;
        end
        %UPDATEJACOBIAN Update the mapping from system to task velocity.
        function updateJacobian(obj, robot)
            R = robot.wTv(1:3,1:3);
            obj.J = [zeros(1,7), zeros(1,3), R(3,:)];
            % angular velocity around the world z axis (yaw rate, valid for
            % small roll and pitch)
            % we do not consider linear velocity and the degrees of
            % freedom of the arm (the zeros part)
        end
        %UPDATEACTIVATION Update the task activation matrix A.
        function updateActivation(obj, robot)
            % not needed for a single equality type task
            obj.A = 1;
        end
    end
end