classdef ActionManager < handle
    %ACTIONMANAGER Store actions and solve the active task-priority stack.
    %
    % An action is represented by a cell array of Task objects. The order in the cell array defines strict priority: element 1 has the highest priority, and each following task uses only the motion left available by the tasks above it.
    %
    % The solver uses the UVMS system velocity convention
    %
    %   ydot = [q_dot; v_nu]
    %
    % where q_dot contains the arm joint velocities and v_nu contains the vehicle velocities expressed in the vehicle frame. Their dimensions are obtained from the robot model when the manager is constructed.

    properties (Access = private)
        actions          % Dictionary: action name -> prioritized task stack.
        currentActionName (1,1) string = "" % Name of the active action.
        dofArm           % Number of manipulator degrees of freedom.
        dofVehicle       % Number of vehicle velocity degrees of freedom.
        dof              % Total dimension of ydot = [q_dot; v_nu].
        satMin           % [dof x 1] original lower system-velocity limits.
        satMax           % [dof x 1] original upper system-velocity limits.
        unifyingTasks = {}    % unified task list to store tasks of all actions.
        previousActionName (1,1) string = ""   % Azione precedente.
        tActionStart = 0                % Istante in cui è stata selezionata l'azione corrente.
        transitionDuration = 2          % Durata della transizione [s].
    end

    properties (Constant, Access = private)
        % The residual damping objective is generated internally rather than represented by a Task, so its regularization parameters live here.
        residualLambda = 1e-4
        residualThreshold = 0.01
        residualGain = 10
    end

    methods
        function obj = ActionManager(robot)
            %ACTIONMANAGER Construct an empty action library for a UVMS model.
            %
            % Input:
            %   robot - UvmsModel whose arm and vehicle dimensions and velocity limits define the system velocity vector handled by this manager.
            %
            % Output:
            %   obj - Initialized ActionManager with no active action.
            obj.actions = configureDictionary("string", "cell");
            obj.dofArm = numel(robot.q);
            obj.dofVehicle = numel(robot.v_nu);
            obj.dof = obj.dofArm + obj.dofVehicle;

            armMax = robot.q_dot_max(:);
            vehicleMax = robot.v_nu_max(:);
            if numel(armMax) ~= obj.dofArm || numel(vehicleMax) ~= obj.dofVehicle || any(~isfinite([armMax; vehicleMax])) || any([armMax; vehicleMax] < 0)
                error('ActionManager:InvalidVelocityLimits', 'q_dot_max and v_nu_max must contain one finite, non-negative limit for each arm and vehicle velocity.');
            end
            obj.satMax = [armMax; vehicleMax];
            obj.satMin = -obj.satMax;
        end

        function addAction(obj, actionName, taskStack)
            %ADDACTION Register a prioritized task stack under a unique name.
            %
            % Inputs:
            %   actionName - Non-empty string scalar used to identify the action in subsequent calls.
            %   taskStack - 1-by-N cell array of Task objects, ordered from highest to lowest priority.
            %
            % Output:
            %   None. This method updates obj.actions in place.
            actionName = string(actionName);

            if ~isscalar(actionName) || ismissing(actionName) || strlength(strtrim(actionName)) == 0
                error('ActionManager:InvalidActionName', 'Action name must be a non-empty string scalar.');
            end
            actionName = strtrim(actionName);

            if ~iscell(taskStack) || isempty(taskStack) || ~all(cellfun(@(task) isa(task, 'Task'), taskStack))
                error('ActionManager:InvalidTaskStack', 'Task stack must be a non-empty cell array of Task objects.');
            end

            if isKey(obj.actions, actionName)
                error('ActionManager:DuplicateAction', 'An action named "%s" is already registered.', actionName);
            end

            % Dictionary values have cell type; the outer cell stores the complete task stack as the single value associated with the key.
            obj.actions(actionName) = {taskStack};
        end

        function [v_nu, q_dot] = computeICAT(obj, robot, t)
            %COMPUTEICAT Compute arm and vehicle velocity references.
            %
            % Inputs:
            %   robot - UvmsModel containing the current state, transforms, goals and sensor data used by the active tasks.
            %   t - Current simulation time [s], used to compute the transition between the previous and the current action.
            %
            % Outputs:
            %   v_nu - [dofVehicle x 1] vehicle velocity expressed in the vehicle frame.
            %   q_dot - [dofArm x 1] manipulator joint velocity [rad/s].
            %
            % The unifying task list is solved in priority order. Each task first updates its reference rate xdotbar, Jacobian J and activation matrix A; A is then scaled by a transition weight: 1 for tasks in both the previous and current action, 0->1 for tasks entering, 1->0 for tasks leaving. The iCAT recursion processes the tasks while preserving higher-priority motion.
            if obj.currentActionName == ""
                error('ActionManager:NoActiveAction', 'Select an action before calling computeICAT.');
            end
        
            % Work on the unifying list, so tasks leaving the action are still computed while they fade out.
            tasks = obj.unifyingTasks;
        
            % Membership of each unifying task in the current and previous action.
            currentAction = obj.isInAction(tasks, obj.currentActionName);
            if obj.previousActionName == ""         % if we are on the first action 
                previousAction = currentAction;     % First action: no transition.
            else
                previousAction = obj.isInAction(tasks, obj.previousActionName); % takes previous action
            end
        
            % Transition progress: 0 at the action switch, 1 after transitionDuration, with a smooth profile.
            s = min(max((t - obj.tActionStart) / obj.transitionDuration, 0), 1);  % to guarantee 0 =< s =< 1
            s = 0.5 * (1 - cos(pi * s)); % sigmoidal function for transition (between 0 e 1)
        
            % Refresh all configuration-dependent task quantities and apply the transition weight to the activation.
            for i = 1:length(tasks)
                tasks{i}.updateReference(robot);
                tasks{i}.updateJacobian(robot);
                tasks{i}.updateActivation(robot);
        
                if currentAction(i) && previousAction(i)
                    w = 1;          % In both actions: always active.
                elseif currentAction(i)
                    w = s;          % Entering: 0 -> 1. smooth transition in
                elseif previousAction(i)
                    w = 1 - s;      % Leaving: 1 -> 0.  smooth transition out
                else
                    w = 0;          % Not used by either action.
                end
                tasks{i}.A = tasks{i}.A * w;   % applying weight to activation of the task
            end
        
            % Start with zero commanded velocity, the full system motion space and the original velocity bounds. Each priority consumes part of the available velocity range.
            ydotbar = zeros(obj.dof,1);
            Qp = eye(obj.dof);
            satMinRemaining = obj.satMin;
            satMaxRemaining = obj.satMax;
            K = eye(obj.dof); % Neutral control-space weighting required by the current iCAT interface.
            for i = 1:length(tasks)
                [Qp, ydotbar, ~, ~, ~, satMinRemaining, satMaxRemaining] = iCAT_task(tasks{i}.A, tasks{i}.J, Qp, ydotbar, tasks{i}.xdotbar, tasks{i}.lambda, tasks{i}.threshold, tasks{i}.gain, satMinRemaining, satMaxRemaining, obj.satMin, obj.satMax, K);
            end
        
            % Use any residual degrees of freedom to drive the system velocity toward zero. As the last-priority task, this cannot alter motion already assigned to higher-priority objectives and must respect the velocity range left by the preceding tasks.
            [~, ydotbar] = iCAT_task(eye(obj.dof), eye(obj.dof), Qp, ydotbar, zeros(obj.dof,1), obj.residualLambda, obj.residualThreshold, obj.residualGain, satMinRemaining, satMaxRemaining, obj.satMin, obj.satMax, K);
        
            % Split ydotbar using the same ordering used to build every task Jacobian: arm joints first, then the vehicle twist.
            q_dot = ydotbar(1:obj.dofArm);
            v_nu = ydotbar(obj.dofArm+1:obj.dof);
        end

        function setCurrentAction(obj, actionName, t)
            %SETCURRENTACTION Select an action by name.
            %
            % Input:
            %   actionName - String scalar previously passed to addAction.
            %
            % Output:
            %   None. This method updates obj.currentActionName in place.
            
            actionName = string(actionName);
            if nargin < 3, t = 0; end
            if ~isscalar(actionName) || ismissing(actionName) || strlength(strtrim(actionName)) == 0
                error('ActionManager:InvalidActionName', 'Action name must be a non-empty string scalar.');
            end
            actionName = strtrim(actionName);

            if ~isKey(obj.actions, actionName)
                error('ActionManager:UnknownAction', 'No action named "%s" has been registered.', actionName);
            end

            if isempty(obj.unifyingTasks)
                error('ActionManager:NoUnifyingList', 'Set the unifying task list before selecting an action.');
            end
            obj.validateUnifyingList();
        
            if actionName ~= obj.currentActionName
                obj.previousActionName = obj.currentActionName;
                obj.currentActionName = actionName;
                obj.tActionStart = t;
            end
        end

        % creates an unified list of all the tasks
        function setUnifyingTaskList(obj, taskList)  
            if ~iscell(taskList) || isempty(taskList) || ~all(cellfun(@(t) isa(t,'Task'), taskList))  % Check that the input is a non-empty cell array of Task objects
                error('ActionManager:InvalidTaskList', 'Unifying list must be a non-empty cell array of Task objects.');   % Raise an error if the task list is invalid
            end
            obj.unifyingTasks = taskList; % Store the validated task list
        end

        % check that all registered tasks are in the unifying list.
        function validateUnifyingList(obj)       
            names = keys(obj.actions);   % Retrieve all registered action names
             for a = 1:numel(names)    % Iterate over all registered actions
                 stack = obj.actions{names(a)};    % Retrieve the task stack associated with the current action
                 for k = 1:numel(stack)    % Iterate over all tasks in the current action                    
                    if ~any(cellfun(@(u) u == stack{k}, obj.unifyingTasks)) % Check whether the current task is in the unifying list
                        error('ActionManager:MissingTask', ...
                            'Task %d of action "%s" is not in the unifying list.', k, names(a));  % Raise an error if the task is missing
                    end
                end
            end
        end
    
        
        function tf = isInAction(obj, tasks, name)
            tf = false(1, numel(tasks));   % Initialize the logical output vector   
            if name == "", return, end     % Return if no action name is provided     
            stack = obj.actions{name};    % Retrieve the task stack associated with the given action    
            for i = 1:numel(tasks)       % Check whether each task belongs to the specified action 
                tf(i) = any(cellfun(@(u) u == tasks{i}, stack));      % Set true if the current task is found in the action stack
            end
        end

    end
end
