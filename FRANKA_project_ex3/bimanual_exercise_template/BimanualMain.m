function BimanualMain()
%BIMANUALMAIN Assemble and run the two-Panda task-priority simulation.
%
% Each arm has its own ActionManager and computes its own 7-dimensional
% joint velocity reference. The two references are concatenated only
% when passed to BimanualSim.

%% Make exercise dependencies visible to MATLAB
addpath('./tools');
addpath('./icat');
addpath('./tpik');

%% Configure the simulation
dt = 0.005;
endTime = 20;
realRobot = false;

% Create the two Panda arms.
wTbLeft = eye(4);
wTbRight = [-1 0 0 1.06;
             0 -1 0 -0.01;
             0  0 1 0;
             0  0 0 1];

leftArm = PandaArm(wTbLeft);
rightArm = PandaArm(wTbRight);

bimanualSystem = BimanualSim(dt, leftArm, rightArm, endTime);

%% Define the object and individual tool goals
objectPosition = [0.5; 0; 0.59];
objectOrientation = RPYToRotationMatrix(0, 0, 0);

% Derive distinct left and right tool goals from the object pose.
lobj = 0.12;

leftToolGoalPosition = objectPosition - [lobj/2; 0; 0];
rightToolGoalPosition = objectPosition + [lobj/2; 0; 0];

rot = RPYToRotationMatrix(0, deg2rad(30), 0);

leftToolGoalOrientation = leftArm.wTt(1:3,1:3) * rot;
rightToolGoalOrientation = rightArm.wTt(1:3,1:3) * rot;

leftArm.setGoal(objectPosition, objectOrientation, ...
    leftToolGoalPosition, leftToolGoalOrientation);

rightArm.setGoal(objectPosition, objectOrientation, ...
    rightToolGoalPosition, rightToolGoalOrientation);

% Define the cooperative object goal.
wTog = [RPYToRotationMatrix(0, 0, 0) [0.60; 0.40; 0.48];
        0 0 0 1];

leftArm.setObjectGoal(wTog);
rightArm.setObjectGoal(wTog);

%% Define named actions as strict-priority task stacks
minimumManipulability = 0.06;
manipulabilityActivationThreshold = 0.07;

leftManipulabilityTask = TaskManipulability(leftArm, "left", ...
    "left manipulability", minimumManipulability, ...
    manipulabilityActivationThreshold);

rightManipulabilityTask = TaskManipulability(rightArm, "right", ...
    "right manipulability", minimumManipulability, ...
    manipulabilityActivationThreshold);

taskToolL = TaskTool(leftArm, "left tool");
taskToolR = TaskTool(rightArm, "right tool");

% Define the individual arm tasks.
jlL = TaskJointLimits(leftArm, "left", "left joint limits");
jlR = TaskJointLimits(rightArm, "right", "right joint limits");

altL = TaskMinAltitude(leftArm, "left", "left min altitude");
altR = TaskMinAltitude(rightArm, "right", "right min altitude");

goToObjectTasks = {jlL, jlR, altL, altR, ...
    leftManipulabilityTask, rightManipulabilityTask, ...
    taskToolL, taskToolR};

% Create one ActionManager for each arm.
actionManagerL = ActionManager(leftArm);
actionManagerR = ActionManager(rightArm);

% Register the reaching actions.
actionManagerL.addAction("go to object", ...
    {jlL, altL, leftManipulabilityTask, taskToolL});

actionManagerR.addAction("go to object", ...
    {jlR, altR, rightManipulabilityTask, taskToolR});

% Register the stop actions.
actionManagerL.addAction("stop", {altL});
actionManagerR.addAction("stop", {altR});

actionManagerL.setCurrentAction("go to object");
actionManagerR.setCurrentAction("go to object");

phase = 1; % 1 = reach/grasp, 2 = move object, 3 = stop

%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, goToObjectTasks);

%% Cooperation parameters
mu0 = 0.1; % must be > 0

%% Run the closed-loop kinematic simulation
tic
for step = 1:bimanualSystem.maxSteps

    % Receive the latest joint measurements.
    [q_left, q_right] = robotUDP.receive(bimanualSystem.time);

    if realRobot
        bimanualSystem.leftArm.q = q_left;
        bimanualSystem.rightArm.q = q_right;
        bimanualSystem.updateKinematics();
    end

    % ---- PHASE 1: REACH AND GRASP ----
    if phase == 1

        % Check whether both tools have reached their grasp poses.
        if step > 1 && ...
                norm(leftArm.positionError) < 2e-3 && ...
                norm(rightArm.positionError) < 2e-3 && ...
                norm(leftArm.orientationError) < 0.02 && ...
                norm(rightArm.orientationError) < 0.02

            % Compute the fixed tool-to-object transforms.
            tTo_l = leftArm.wTt \ leftArm.wTo;
            tTo_r = rightArm.wTt \ rightArm.wTo;

            % Create the object velocity tasks.
            leftObjTaskAm = TaskObjectVelocity(leftArm, ...
                "left object velocity Am", tTo_l);

            rightObjTaskAm = TaskObjectVelocity(rightArm, ...
                "right object velocity Am", tTo_r);

            leftObjTaskAc = TaskObjectVelocity(leftArm, ...
                "left object velocity Ac", tTo_l);

            rightObjTaskAc = TaskObjectVelocity(rightArm, ...
                "right object velocity Ac", tTo_r);

            % Register the non-cooperative actions.
            actionManagerL.addAction("Am", ...
                {jlL, altL, leftManipulabilityTask, leftObjTaskAm});

            actionManagerR.addAction("Am", ...
                {jlR, altR, rightManipulabilityTask, rightObjTaskAm});

            % Register the cooperative actions.
            actionManagerL.addAction("Ac", ...
                {leftObjTaskAc, jlL, altL, leftManipulabilityTask});

            actionManagerR.addAction("Ac", ...
                {rightObjTaskAc, jlR, altR, rightManipulabilityTask});

            phase = 2;

            % Compute the first joint velocity references.
            qdL = actionManagerL.computeICAT();
            qdR = actionManagerR.computeICAT();

        else
            % Continue reaching the grasp poses.
            qdL = actionManagerL.computeICAT();
            qdR = actionManagerR.computeICAT();
        end

    % ---- PHASE 2: COOPERATIVE OBJECT MOTION ----
    elseif phase == 2

        % Compute the desired object velocity.
        [objAngErr, objLinErr] = CartesianError( ...
            wTog, leftArm.wTt * tTo_l);

        xbar = [objAngErr; objLinErr];

        % (1) Each agent independently solves Am.
        leftObjTaskAm.xdotbar = xbar;
        rightObjTaskAm.xdotbar = xbar;

        actionManagerL.setCurrentAction("Am");
        actionManagerR.setCurrentAction("Am");

        qdL = actionManagerL.computeICAT();
        qdR = actionManagerR.computeICAT();

        % (2) Compute the non-cooperative object velocities.
        JoL = leftObjTaskAm.objectJacobian();
        JoR = rightObjTaskAm.objectJacobian();

        xdotL = JoL * qdL;
        xdotR = JoR * qdR;

        % Compute the admissible object velocity spaces.
        HL = JoL * pinv(JoL);
        HR = JoR * pinv(JoR);

        % (3) Compute the cooperative coordination policy.
        [xtL, xtR, xhat, muL, muR] = ...
            CooperativeCoordination(xbar, xdotL, xdotR, ...
            HL, HR, mu0);

        % (4) Each agent solves the cooperative action Ac.
        leftObjTaskAc.xdotbar = xtL;
        rightObjTaskAc.xdotbar = xtR;

        actionManagerL.setCurrentAction("Ac");
        actionManagerR.setCurrentAction("Ac");

        qdL = actionManagerL.computeICAT();
        qdR = actionManagerR.computeICAT();

        % Check whether the object has reached its goal.
        if norm(objLinErr) < 5e-3 && norm(objAngErr) < 0.02
            actionManagerL.setCurrentAction("stop");
            actionManagerR.setCurrentAction("stop");
            phase = 3;
        end
    end

    % ---- APPLY JOINT VELOCITIES ----
    if phase == 3

        % Execute only the minimum altitude task.
        actionManagerL.computeICAT();
        actionManagerR.computeICAT();

        % Set all joint velocities to zero.
        q_dot = zeros(14,1);

    else
        q_dot = [qdL; qdR];
    end

    bimanualSystem.step(q_dot);

    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);

    if mod(step, round(1/dt)) == 0
        fprintf('t = %.2f s (phase %d)\n', ...
            bimanualSystem.time, phase);
    end

    SlowdownToRealtime(dt);

end % end simulation loop

%% Review results and release communication resources
logger.plotAll();
delete(robotUDP);

end % end function