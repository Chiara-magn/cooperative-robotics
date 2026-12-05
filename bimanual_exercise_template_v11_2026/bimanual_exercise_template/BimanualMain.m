function BimanualMain()
%BIMANUALMAIN Assemble and run the two-Panda task-priority simulation.
%
% The control vector is q_dot = [q_dot_left; q_dot_right]. At every sample the active task hierarchy computes this fourteen-dimensional reference, BimanualSim integrates it, UDPInterface sends the resulting state or command, and SimulationLogger stores the signals required for analysis.
%% Make exercise dependencies visible to MATLAB
% if you have issues, clear the paths from Home -> Set Path to avoid
% ambiguities with other scripts
addpath('./tools');
addpath('./icat');
addpath('./tpik');

%% Configure the simulation
dt = 0.005;
endTime = 20;
realRobot = false;

% Each PandaArm loads the common mechanical model from panda.mat. The two instances differ only through their fixed world-to-base transforms.
wTbLeft = eye(4);
wTbRight = [-1 0 0 1.06; 0 -1 0 -0.01; 0 0 1 0; 0 0 0 1]; 
leftArm = PandaArm(wTbLeft);
rightArm = PandaArm(wTbRight);
bimanualSystem = BimanualSim(dt, leftArm, rightArm, endTime);

%% Define the object and individual tool goals
objectPosition = [0.5; 0; 0.59];
objectOrientation = RPYToRotationMatrix(0, 0, 0);

% Derive distinct left and right tool goals from the object pose and the desired grasp transforms.
lobj = 0.12;
leftToolGoalPosition  = objectPosition - [lobj/2; 0; 0];
rightToolGoalPosition = objectPosition + [lobj/2; 0; 0];

rot = RPYToRotationMatrix(0, deg2rad(30), 0);
leftToolGoalOrientation  = leftArm.wTt(1:3,1:3)  * rot;
rightToolGoalOrientation = rightArm.wTt(1:3,1:3) * rot;

leftArm.setGoal(objectPosition, objectOrientation, leftToolGoalPosition, leftToolGoalOrientation);
rightArm.setGoal(objectPosition, objectOrientation, rightToolGoalPosition, rightToolGoalOrientation);

% The cooperative-motion object goal is stored now for tasks introduced in the following exercise phases.
wTog = [RPYToRotationMatrix(0, 0, 0) [0.65; -0.35; 0.28]; 0 0 0 1];
leftArm.setObjectGoal(wTog);
rightArm.setObjectGoal(wTog);

%% Define named actions as strict-priority task stacks
minimumManipulability = 0.06;
manipulabilityActivationThreshold = 0.07;
leftManipulabilityTask = TaskManipulability(leftArm, "left", "left manipulability", minimumManipulability, manipulabilityActivationThreshold);
rightManipulabilityTask = TaskManipulability(rightArm, "right", "right manipulability", minimumManipulability, manipulabilityActivationThreshold);
leftToolTask = TaskTool(leftArm, "left", "left tool");
rightToolTask = TaskTool(rightArm, "right", "right tool");
jlL  = TaskJointLimits(leftArm,  "left",  "left joint limits");
jlR  = TaskJointLimits(rightArm, "right", "right joint limits");
altL = TaskMinAltitude(leftArm,  "left",  "left min altitude");
altR = TaskMinAltitude(rightArm, "right", "right min altitude");
goToObjectTasks = {jlL, jlR, altL, altR, leftManipulabilityTask, rightManipulabilityTask, leftToolTask, rightToolTask};

actionManager = ActionManager(bimanualSystem);
actionManager.addAction("go to object", goToObjectTasks);
actionManager.addAction("stop", {altL, altR});
actionManager.setCurrentAction("go to object");

phase = 1; % 1 = reach/grasp, 2 = move object, 3 = stop
rigidTask = [];

%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, goToObjectTasks);

%% Run the closed-loop kinematic simulation
tic
for step = 1:bimanualSystem.maxSteps
    % In real-robot mode, replace the simulated configuration with the latest measurements before computing the new reference.
    [q_left, q_right] = robotUDP.receive(bimanualSystem.time);
    if realRobot
        bimanualSystem.leftArm.q = q_left;
        bimanualSystem.rightArm.q = q_right;
        bimanualSystem.updateKinematics();
    end

    % Phase transitions before solving the strict-priority hierarchy
    % ---- FASE 1 -> FASE 2 ---- % <--
    % passa al trasporto quando entrambi gli utensili sono arrivati ai punti di presa
    if phase == 1 && step > 1 && ...
            norm(leftArm.positionError) < 2e-3 && norm(rightArm.positionError) < 2e-3 && ...
            norm(leftArm.orientationError) < 0.02 && norm(rightArm.orientationError) < 0.02
        % Freeze relative grasp transforms at the current pose before updating tool goals
        rigidTask = TaskRigidConstraint(leftArm, rightArm, "rigid constraint");

        % Compute new tool goals so the grasped object reaches wTog: wTg = wTog * inv(tTo)
        leftArm.wTg  = wTog / rigidTask.tTo_l;
        rightArm.wTg = wTog / rigidTask.tTo_r;

        moveObjectTasks = {rigidTask, jlL, jlR, altL, altR, leftManipulabilityTask, rightManipulabilityTask, leftToolTask, rightToolTask};
        actionManager.addAction("move object", moveObjectTasks);
        actionManager.setCurrentAction("move object");
        phase = 2;

    % ---- FASE 2 -> FASE 3 ---- % <--
    % passa allo stop quando l'oggetto è arrivato in wTog
    elseif phase == 2 && ...
            norm(leftArm.positionError) < 5e-3 && norm(rightArm.positionError) < 5e-3 && ...
            norm(leftArm.orientationError) < 0.02 && norm(rightArm.orientationError) < 0.02
        actionManager.setCurrentAction("stop");
        phase = 3;
    end

    % Update the active tasks and solve their strict-priority hierarchy.
    % <-- CAMBIATO: in fase 3 tutti i giunti a zero (come chiede l'esercizio);
    % <-- il task di manipolabilità nello stack "stop" continuava a muovere il braccio destro
    if phase == 3
        q_dot = zeros(14,1);
    else
        q_dot = actionManager.computeICAT();
    end

    % Integrate both arms and refresh their transforms and Jacobians.
    bimanualSystem.step(q_dot);

    % Send either velocity commands to the physical robots or joint positions to PyBullet, then store the completed sample.
    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);

    if mod(step, round(1/dt)) == 0
        fprintf('t = %.2f s (phase %d)\n', bimanualSystem.time, phase);
    end
    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();
delete(robotUDP);
end


% da verificare 
% jlL  = TaskJointLimits(leftArm,  "left",  "left joint limits");
% jlR  = TaskJointLimits(rightArm, "right", "right joint limits");
% altL = TaskMinAltitude(leftArm,  "left",  "left min altitude");
% altR = TaskMinAltitude(rightArm, "right", "right min altitude");
% 
% goToObjectTasks = {jlL, jlR, altL, altR, leftManipulabilityTask, rightManipulabilityTask, leftToolTask, rightToolTask};
% actionManager.addAction("go to object", goToObjectTasks);
% actionManager.addAction("stop", {altL, altR});          % fase 3: solo altitudine
% 
% % in fase 2:
% moveObjectTasks = {rigidTask, jlL, jlR, altL, altR, leftManipulabilityTask, rightManipulabilityTask, leftToolTask, rightToolTask};
