classdef SimulationLogger < handle
    %SIMULATIONLOGGER Preallocate, store and plot UVMS simulation signals.
    %
    % One column is reserved for each simulation sample. In addition to the robot state, the logger stores the diagonal of every task activation matrix and the complete task reference-rate vector at every iteration.

    properties
        t            % [1 x N] simulation time samples [s].
        q            % [7 x N] arm joint positions [rad].
        q_dot        % [7 x N] arm joint velocities [rad/s].
        eta          % [6 x N] vehicle pose [x y z roll pitch yaw]'.
        v_nu         % [6 x N] vehicle body-frame twists [vx vy vz p q r]'.
        a            % [M x N x T] diagonals of task activation matrices.
        xdotbar_task % [T x N] cell array of task reference-rate vectors.
        robot        % UvmsModel handle read during logging.
        task_set     % Cell array of Task handles, in priority order.

        % Exercise 1 plots
        altitude
        alignmentError
        distanceError
        phase
        desiredDepth

    end

    methods
        function obj = SimulationLogger(maxLoops, robotModel, task_set)
            %SIMULATIONLOGGER Allocate storage for a complete simulation.
            %
            % Inputs:
            %   maxLoops  - Maximum number of samples to store.
            %   robotModel - UvmsModel handle whose state will be logged.
            %   task_set  - Cell array of Task objects to monitor.
            %
            % Output:
            %   obj - Initialized SimulationLogger handle object.
            obj.robot = robotModel;
            obj.task_set = task_set;

            obj.t = zeros(1, maxLoops);
            obj.q = zeros(7, maxLoops);
            obj.q_dot = zeros(7, maxLoops);
            obj.eta = zeros(6, maxLoops);
            obj.v_nu = zeros(6, maxLoops);

            % Exercise 1 signals are initialized lazily during logging.
            obj.altitude = zeros(1, maxLoops);
            obj.alignmentError = zeros(1, maxLoops);
            obj.distanceError = zeros(1, maxLoops);
            obj.phase = zeros(1, maxLoops);
            obj.desiredDepth = zeros(1, maxLoops);

            % Tasks may have different dimensions. Allocate the first axis to the largest task and leave unused entries equal to zero.
            maxDiagSize = max(cellfun(@(t) size(t.A,1), task_set));
            obj.a = zeros(maxDiagSize, maxLoops, length(task_set));

            % A cell array is required because task reference vectors may have different lengths.
            obj.xdotbar_task = cell(length(task_set), maxLoops);
        end

        function update(obj, t, loop, phase, alignTask)
            %UPDATE Store one sample of robot and task data.
            %
            % Inputs:
            %   t    - Current simulation time [s].
            %   loop - One-based destination column in the preallocated arrays.
            %
            % Output:
            %   None. Writes into the logger arrays in place.

            % Copy the current state from the shared UvmsModel handle.
            obj.t(loop) = t;
            obj.q(:, loop) = obj.robot.q;
            obj.q_dot(:, loop) = obj.robot.q_dot;
            obj.eta(:, loop) = obj.robot.eta;
            obj.v_nu(:, loop) = obj.robot.v_nu;

            % Exercise 1 data
            obj.altitude(loop) = obj.robot.altitude;
            obj.phase(loop) = phase;            
            obj.alignmentError(loop) = alignTask.theta;           
            obj.distanceError(loop) = alignTask.err;
            obj.desiredDepth(loop) = obj.robot.wTgv(3,4);

            % Only the activation diagonal is required because task activation matrices are diagonal by construction in the iCAT formulation.
            for i = 1:length(obj.task_set)
                diagA = diag(obj.task_set{i}.A);           % extract diagonal
                obj.a(1:length(diagA), loop, i) = diagA;
                obj.xdotbar_task{i, loop} = obj.task_set{i}.xdotbar;
            end
        end
        % function plotActivations(obj)
        % 
        %     valid = obj.phase > 0;
        %     changeIndices = find(diff(obj.phase) ~= 0 & obj.phase(1:end-1) > 0) + 1;
        %     changeTimes = obj.t(changeIndices);
        % 
        %     figure;
        %     hold on;
        %     grid on;
        % 
        %     for i = 1:size(obj.a,3)
        % 
        %         activation = squeeze(obj.a(:,:,i));
        % 
        %         % Maximum activation among task components
        %         activationMax = max(activation,[],1);
        % 
        %         plot(obj.t(valid), activationMax(valid), ...
        %              'LineWidth',1.2, ...
        %              'DisplayName',class(obj.task_set{i}));
        %     end
        % 
        %     xlabel('Time [s]');
        %     ylabel('Activation');
        %     title('Task activation functions');
        % 
        %     ylim([-0.05 1.05]);
        %     legend('Location','bestoutside');
        % 
        %     % line to separate plots
        %     for k = 1:length(changeTimes)
        %         xline(changeTimes(k), 'k--', 'LineWidth', 1);
        %     end
        % end
        % 
        % function plotDepth(obj)
        % 
        %     valid = obj.phase > 0;
        %     changeIndices = find(diff(obj.phase) ~= 0 & obj.phase(1:end-1) > 0) + 1;
        %     changeTimes = obj.t(changeIndices);
        % 
        %     figure;
        %     hold on;
        %     grid on;
        % 
        %     plot(obj.t(valid),obj.eta(3,valid), ...
        %          'b','LineWidth',1.5);
        % 
        %     plot(obj.t(valid),obj.desiredDepth(valid), ...
        %          'r--','LineWidth',1.5);
        % 
        %     xlabel('Time [s]');
        %     ylabel('World z [m]');
        %     title('Vehicle depth tracking');
        % 
        %     legend('Actual depth','Desired depth');
        % 
        %     % line to separate plots
        %     for k = 1:length(changeTimes)
        %         xline(changeTimes(k), 'k--', 'LineWidth', 1);
        %     end
        % end
        % 
        % function plotAlignment(obj)
        % 
        %     valid = obj.phase > 0;
        %     changeIndices = find(diff(obj.phase) ~= 0 & obj.phase(1:end-1) > 0) + 1;
        %     changeTimes = obj.t(changeIndices);
        % 
        %     figure;
        %     hold on;
        %     grid on;
        % 
        %     plot(obj.t(valid),rad2deg(abs(obj.alignmentError(valid))), ...
        %          'b','LineWidth',1.5);
        % 
        %     xlabel('Time [s]');
        %     ylabel('Alignment error [deg]');
        %     title('Vehicle alignment to target');
        % 
        %     % line to separate plots
        %     for k = 1:length(changeTimes)
        %         xline(changeTimes(k), 'k--', 'LineWidth', 1);
        %     end
        % end
        % 
        % function plotAltitude(obj)
        % 
        %     valid = obj.phase > 0;
        %     changeIndices = find(diff(obj.phase) ~= 0 & obj.phase(1:end-1) > 0) + 1;
        %     changeTimes = obj.t(changeIndices);
        % 
        %     figure;
        %     hold on;
        %     grid on;
        % 
        %     plot(obj.t(valid), obj.altitude(valid), ...
        %          'b', 'LineWidth', 1.5);
        % 
        %     yline(2.0, 'r--', 'Minimum altitude');
        %     yline(3.0, 'k--', 'Activation boundary');
        % 
        %     xlabel('Time [s]');
        %     ylabel('Altitude [m]');
        %     title('Vehicle altitude');
        % 
        %     legend('Actual altitude', ...
        %            'Minimum altitude', ...
        %            'Activation boundary');
        %     % line to separate plots
        %     for k = 1:length(changeTimes)
        %         xline(changeTimes(k), 'k--', 'LineWidth', 1);
        %     end
        % end
        % 
        % function plotAll(obj)
        %     %PLOTALL Plot the principal state and task-activation histories.
        %     %
        %     % Input/output:
        %     %   None. Creates MATLAB figures from the stored arrays.
        % 
        %     % Figure 1: manipulator generalized coordinates and velocities.
        %     figure(1);
        %     subplot(2,1,1);
        %     plot(obj.t, obj.q, 'LineWidth', 1);
        %     legend('q_1','q_2','q_3','q_4','q_5','q_6','q_7');
        %     subplot(2,1,2);
        %     plot(obj.t, obj.q_dot, 'LineWidth', 1);
        %     legend('qd_1','qd_2','qd_3','qd_4','qd_5','qd_6','qd_7');
        % 
        %     % Figure 2: vehicle world pose and body-frame twist.
        %     figure(2);
        %     subplot(2,1,1);
        %     plot(obj.t, obj.eta, 'LineWidth', 1);
        %     legend('x','y','z','roll','pitch','yaw');
        %     subplot(2,1,2);
        %     plot(obj.t, obj.v_nu, 'LineWidth', 1);
        %     legend('xdot','ydot','zdot','omega_x','omega_y','omega_z');
        % 
        %     % Figure 3: one subplot per task. Each curve is one diagonal activation component and therefore remains between zero and one.
        %     figure(3);
        %     for i = 1:size(obj.a,3)
        %         subplot(size(obj.a,3),1,i);
        %         plot(obj.t, squeeze(obj.a(:, :, i))', 'LineWidth', 1);
        %         title(['Task ', num2str(i), ' Activations (diagonal)']);
        %     end
        %     % New plot for Exercise 1
        %      obj.plotActivations();
        %      obj.plotAltitude();
        %      obj.plotDepth();
        %      obj.plotAlignment();
        % end
                function plotAll(obj)
            %PLOTALL Plot the principal state and task-activation histories.
            %
            % Input/output:
            %   None. Creates MATLAB figures from the stored arrays.

            % ---------------------------------------------------------------
            % Figure originali del template
            % ---------------------------------------------------------------

            % Figure 1: manipulator generalized coordinates and velocities.
            figure(1);
            subplot(2,1,1);
            plot(obj.t, obj.q, 'LineWidth', 1);
            legend('q_1','q_2','q_3','q_4','q_5','q_6','q_7');
            subplot(2,1,2);
            plot(obj.t, obj.q_dot, 'LineWidth', 1);
            legend('qd_1','qd_2','qd_3','qd_4','qd_5','qd_6','qd_7');

            % Figure 2: vehicle world pose and body-frame twist.
            figure(2);
            subplot(2,1,1);
            plot(obj.t, obj.eta, 'LineWidth', 1);
            legend('x','y','z','roll','pitch','yaw');
            subplot(2,1,2);
            plot(obj.t, obj.v_nu, 'LineWidth', 1);
            legend('xdot','ydot','zdot','omega_x','omega_y','omega_z');

            % Figure 3: one subplot per task. Each curve is one diagonal activation component and therefore remains between zero and one.
            figure(3);
            for i = 1:size(obj.a,3)
                subplot(size(obj.a,3),1,i);
                plot(obj.t, squeeze(obj.a(:, :, i))', 'LineWidth', 1);
                title(['Task ', num2str(i), ' Activations (diagonal)']);
            end

            % ---------------------------------------------------------------
            % Grafici dell'Esercizio 1
            % ---------------------------------------------------------------

            % Campioni effettivamente registrati
            valid = obj.phase > 0;

            % Istanti in cui cambia l'azione (linee verticali)
            changeIndices = find(diff(obj.phase) ~= 0 & obj.phase(1:end-1) > 0) + 1;
            changeTimes = obj.t(changeIndices);

            % Figure 4: funzioni di attivazione di tutti i task (1.2)
            figure(4); clf;
            hold on;
            grid on;
            % Un colore diverso per task; tratteggio alternato per vedere
            % le curve sovrapposte
            colors = hsv(size(obj.a,3));
            styles = {'-', '--'};
            for i = 1:size(obj.a,3)
                activation = squeeze(obj.a(:,:,i));
                % Attivazione massima tra le componenti del task
                activationMax = max(activation,[],1);
                plot(obj.t(valid), activationMax(valid), ...
                     'Color', colors(i,:), ...
                     'LineStyle', styles{mod(i-1,2)+1}, ...
                     'LineWidth', 1.5, ...
                     'DisplayName', class(obj.task_set{i}));
            end
            xlabel('Time [s]');
            ylabel('Activation [-]');
            title('Task activation functions');
            ylim([-0.05 1.05]);
            legend('Location','east','Interpreter','none');
            for k = 1:length(changeTimes)
                xline(changeTimes(k), 'k--', 'LineWidth', 1, ...
                      'HandleVisibility', 'off');
            end

            % Figure 5: altitudine con le soglie di attivazione (1.3)
            figure(5); clf;
            hold on;
            grid on;
            plot(obj.t(valid), obj.altitude(valid), 'b', 'LineWidth', 1.5);
            % Le soglie devono coincidere con quelle di Task_min_altitude
            yline(2.0, 'r--', 'Minimum altitude');
            yline(3.0, 'k--', 'Activation boundary');
            xlabel('Time [s]');
            ylabel('Altitude [m]');
            title('Vehicle altitude');
            legend('Actual altitude', ...
                   'Minimum altitude', ...
                   'Activation boundary');
            for k = 1:length(changeTimes)
                xline(changeTimes(k), 'k--', 'LineWidth', 1, ...
                      'HandleVisibility', 'off');
            end

            % Figure 6: profondita' reale e desiderata (1.3)
            figure(6); clf;
            hold on;
            grid on;
            plot(obj.t(valid), obj.eta(3,valid), 'b', 'LineWidth', 1.5);
            plot(obj.t(valid), obj.desiredDepth(valid), 'r--', 'LineWidth', 1.5);
            xlabel('Time [s]');
            ylabel('World z [m]');
            title('Vehicle depth tracking');
            legend('Actual depth', 'Desired depth');
            for k = 1:length(changeTimes)
                xline(changeTimes(k), 'k--', 'LineWidth', 1, ...
                      'HandleVisibility', 'off');
            end

            % Figure 7: errore di allineamento al nodulo (1.4)
            figure(7); clf;
            hold on;
            grid on;
            plot(obj.t(valid), rad2deg(abs(obj.alignmentError(valid))), ...
                 'b', 'LineWidth', 1.5);
            % Soglia thetaTol usata nel main
            yline(rad2deg(0.05), 'r--', 'Alignment threshold');
            xlabel('Time [s]');
            ylabel('Alignment error [deg]');
            title('Vehicle alignment to target');
            legend('Alignment error', 'Alignment threshold');
            for k = 1:length(changeTimes)
                xline(changeTimes(k), 'k--', 'LineWidth', 1, ...
                      'HandleVisibility', 'off');
            end

            % Figure 8: errore di distanza dal nodulo
            figure(8); clf;
            hold on;
            grid on;
            plot(obj.t(valid), abs(obj.distanceError(valid)), ...
                 'b', 'LineWidth', 1.5);
            % Soglia rhoTol usata nel main
            yline(0.05, 'r--', 'Distance threshold');
            xlabel('Time [s]');
            ylabel('Distance error [m]');
            title('Vehicle distance to target');
            legend('Distance error', 'Distance threshold');
            for k = 1:length(changeTimes)
                xline(changeTimes(k), 'k--', 'LineWidth', 1, ...
                      'HandleVisibility', 'off');
            end
        end
    end
end
