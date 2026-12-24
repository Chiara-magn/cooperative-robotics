%% ROBUST UVMS TASK-PRIORITY EXERCISE
% This script assembles the main blocks of the control architecture:
%
%   task definitions -> ActionManager/iCAT -> kinematic simulator -> Unity
%
% At every iteration, the Kinematic Control Layer computes the system velocity ydot = [q_dot; v_nu].
% UvmsSim integrates this reference directly; in a real robot, a Dynamic Control Layer would track the same reference.
%
% Run this script with the current MATLAB folder set to the template root so that the relative paths below resolve consistently.

%% Make exercise dependencies visible to MATLAB
addpath('./tools');
addpath('./icat');
addpath('./robust_robot');
addpath('./tpik');
clc; clear; close all;

%% Configure and initialize the simulation
% dt is both the integration step and the nominal controller sample time.
dt       = 0.05;
endTime  = 40;

% UvmsModel owns state and kinematics; UvmsSim updates that shared handle.
robotModel = UvmsModel();
sim = UvmsSim(dt, robotModel, endTime);

% Unity is used only as viewer/sensor endpoint; it is not the simulator.
unity = UnityInterface("127.0.0.1");

%% Define one action as a strict-priority stack of tasks
% The first cell is the highest-priority task.
task_position = Task_position();
task_orientation = Task_horizontal();
task_altitude = Task_min_altitude();
task_zero_altitude_control = Task_landing_altitude();
task_tool = TaskTool();
task_nodule = Task_align_approach();
task_stop = Task_vehicle_stop();
task_yaw = Task_vehicle_yaw();

safe_navigation = {task_altitude, task_orientation, task_position, task_yaw};
align = {task_altitude, task_orientation, task_nodule};
landing = {task_orientation, task_nodule, task_zero_altitude_control};
move_tool_tasks = {task_stop, task_tool};

% Actions are registered and selected by name; the task order still defines strict priority within each action.
actionManager = ActionManager(robotModel);

actionManager.addAction("safe_navigation", safe_navigation);
actionManager.addAction("align", align);
actionManager.addAction("landing", landing);
actionManager.addAction("move_tool", move_tool_tasks);

% Unifying list, written by hand. It must contain every task of every action.
% Priority order: safety first, then attitude, then position.
unifying = {task_stop, task_altitude, task_orientation, task_nodule, ...
            task_zero_altitude_control, task_position, task_yaw, task_tool};


actionManager.setUnifyingTaskList(unifying);

actionManager.setCurrentAction("safe_navigation", 0);

% The logger monitors every task in the unifying list.
task_set = unifying;

%% Set desired poses
% Positions are in metres and orientations are [roll pitch yaw] in radians. Both poses are expressed in the inertial/world frame.

% Vehicle goal
w_vehicle_goal_position = [10.5, 37.5, -38]';
w_vehicle_goal_orientation = [0, -0.06, 0.5];

% Arm goal
w_arm_goal_position = [12.2025, 37.3748, -39.8860]';
w_arm_goal_orientation = [0, pi, pi/2];

% Initial position
robotModel.eta = [12 36 -33 0 0 0]';

% Store the goals as homogeneous transforms in the shared model.
robotModel.setGoal(w_arm_goal_position, w_arm_goal_orientation, w_vehicle_goal_position, w_vehicle_goal_orientation);


% ADDED !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
% robotModel.updateTransformations();


% Preallocate one column for the initial state plus all integration steps.
logger = SimulationLogger(ceil(endTime/dt)+1, robotModel, task_set);

%% Run the closed-loop kinematic simulation
phase = 1;                 % 1 = navigazione, 2 = allineamento, 3 = landing, 4 = move tool
distThreshold = 0.3;       % [m] distanza dal waypoint per iniziare l'allineamento
thetaTol = 0.05;           % [rad]
rhoTol = 0.05;             % [m]
landedThreshold = 0.1;     % [m] altitudine sotto cui il veicolo e' atterrato

% Aspetta la prima altitudine valida da Unity (massimo 5 s)
t0 = tic;
robotModel.altitude = unity.receiveAltitude(robotModel);
while ~isfinite(robotModel.altitude)
    unity.send(robotModel);
    pause(0.05);
    robotModel.altitude = unity.receiveAltitude(robotModel);
    if toc(t0) > 5
        error('Nessuna altitudine valida da Unity.');
    end
end

tic
for step = 1:sim.maxSteps
    % Read the newest sensor sample. If none is available, the interface keeps the previous altitude value.
    robotModel.altitude = unity.receiveAltitude(robotModel);

    % Action switching
    distGoal = norm(robotModel.eta(1:2) - w_vehicle_goal_position(1:2));
    if phase == 1 && distGoal < distThreshold
        actionManager.setCurrentAction("align", sim.time);
        phase = 2;
        fprintf('Align started at t = %.2f s\n', sim.time);
    elseif phase == 2 && abs(task_nodule.theta) < thetaTol && abs(task_nodule.err) < rhoTol
        actionManager.setCurrentAction("landing", sim.time);
        phase = 3;
        fprintf('Landing started at t = %.2f s\n', sim.time);
    elseif phase == 3 && robotModel.altitude < landedThreshold
        actionManager.setCurrentAction("move_tool", sim.time);
        phase = 4;
        fprintf('Move tool started at t = %.2f s\n', sim.time);
    end

    % Update every task and solve the current strict-priority hierarchy.
    [v_nu, q_dot] = actionManager.computeICAT(robotModel, sim.time);

    % DEBUG: ferma la simulazione al primo NaN/Inf
    if any(~isfinite([v_nu(:); q_dot(:)]))
        fprintf('NaN a t = %.3f s, fase %d, alt = %g\n', sim.time, phase, robotModel.altitude);
        disp(robotModel.eta')
        for i = 1:numel(unifying)
            t = unifying{i};
            p = properties(t);
            for k = 1:numel(p)
                val = t.(p{k});
                if isnumeric(val) && any(~isfinite(val(:)))
                    fprintf('  NaN/Inf in %s.%s\n', class(t), p{k});
                end
            end
        end
        error('Simulazione fermata al primo NaN');
    end

    % Una volta atterrato il veicolo non puo' muoversi, nemmeno durante la transizione.
    if phase == 4
        v_nu = zeros(6,1);
    end

    % Integrate arm and vehicle velocities, then refresh all transforms.
    sim.step(v_nu, q_dot);

    % Send the state after integration so the viewer displays the new sample.
    unity.send(robotModel);

    % Store state, task references and activations at the current sample.
    % logger.update(sim.time, sim.loopCounter); (obj, t, loop, phase, alignTask)
    logger.update( ...
    sim.time, ...
    sim.loopCounter, ...
    phase, ...
    task_nodule);

    % misalignment calculation for test and verification
    R = robotModel.wTv(1:3,1:3);
    zv = R(:,3);
    misalignment = norm([0;0;1] - zv);

    % Print a compact status update approximately once per simulated second.
    if mod(sim.loopCounter, round(1 / sim.dt)) == 0
        fprintf('t = %.2f s | fase %d | alt = %.2f m | distGoal = %.2f m\n', ...
            sim.time, phase, robotModel.altitude, distGoal);
        % fprintf('misalignment = %.4f\n', misalignment);
    end

    % Busy-wait until one sample period has elapsed when real-time playback is desired.
    % Remove this call to execute the simulation as fast as possible.
    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();

% Explicit deletion closes UDP sockets before the script terminates.
delete(unity);