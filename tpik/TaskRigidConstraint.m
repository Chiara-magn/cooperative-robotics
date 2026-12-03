classdef TaskRigidConstraint < Task
    %TASKTOOL Six-dimensional Cartesian pose task for one Panda tool.
    %
    % The task is bound to one PandaArm when it is constructed. The arm identifier is retained only to embed the local [6x7] Jacobian in the correct half of the bimanual [6x14] Jacobian.


    properties
        %% this task has to handle both Panda arms to work
        leftRobot
        rightRobot
        tTo_l  %tool to object transform for left robot, as a property becouse is fixed 
        tTo_r  %tool to object transform for right robot

    end

    methods
        function obj = TaskRigidConstraint(leftRobot, rightRobot, taskName)
            
            if ~isa(leftRobot,'PandaArm')
                error('Left robot must be a PandaArm handle.');
            end
            if ~isa(rightRobot,'PandaArm')
                error('Right robot must be a PandaArm handle.');
            end
        
            obj.leftRobot  = leftRobot;
            obj.rightRobot = rightRobot;
        
            obj.taskName = string(taskName);
                
            % ===== CHECK =====

            [angErrL, linErrL] = CartesianError( ...
                                leftRobot.wTg,...
                                leftRobot.wTt);
                            
            [angErrR, linErrR] = CartesianError( ...
                                rightRobot.wTg,...
                                rightRobot.wTt);
            
            graspLinearTolerance = 0.01;  % 1 cm
            graspAngularTolerance = deg2rad(5);

            if norm(linErrL) > graspLinearTolerance || ...
               norm(angErrL) > graspAngularTolerance
            
                warning(['Left tool has not reached grasp pose. ' ...
                       'Position error = ' num2str(norm(linErrL)) ...
                       ', orientation error = ' num2str(rad2deg(norm(angErrL))) ' deg']);
            end
            
            if norm(linErrR) > graspLinearTolerance || ...
               norm(angErrR) > graspAngularTolerance
            
                warning(['Right tool has not reached grasp pose. ' ...
                       'Position error = ' num2str(norm(linErrR)) ...
                       ', orientation error = ' num2str(rad2deg(norm(angErrR))) ' deg']);
            end

            % calculation of transform from tool to object, 
            % by doing inverse of world to tool composed with world to object for the two robots
            obj.tTo_l = leftRobot.wTt  \ leftRobot.wTo;  % left robot transformation
            obj.tTo_r = rightRobot.wTt \ rightRobot.wTo; % right robot transformation

            % for debugging purposes, to see if grasps are ok<
            disp('Frozen grasp transforms')

            disp(obj.tTo_l(1:3,4))
            disp(obj.tTo_r(1:3,4))
        end

        function updateReference(obj)
            obj.xdotbar = zeros(6,1);
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Embed the selected arm Jacobian in the fourteen-dimensional control space.
            %
            % Output:
            %   None. Updates obj.J with columns ordered as [left arm; right arm].
            %% function to calculate rigid constraint transformation from tool to object
                                               
            r_l = obj.leftRobot.wTt(1:3,1:3) * obj.tTo_l(1:3,4);         % tool -> object, with respect to world
            S_r_l = skew(r_l);                                   % skew matrix left
            r_r = obj.rightRobot.wTt(1:3,1:3) * obj.tTo_r(1:3,4);         % tool -> object, with respect to world
            S_r_r = skew(r_r);                                   % skew matrix left
            H_l = [eye(3) zeros(3,3); -S_r_l eye(3)];            
            H_r = [eye(3) zeros(3,3); -S_r_r eye(3)];            
            wJo_l = H_l*obj.leftRobot.wJt;      
            wJo_r = H_r*obj.rightRobot.wJt; 
            obj.J = [wJo_l -wJo_r];

        end

        function updateActivation(obj)
            %UPDATEACTIVATION Keep all six Cartesian components fully active.
            obj.A = eye(6);

        end

        function attachObject(obj, wTo)
            % da chiamare UNA volta sola, quando i tool hanno raggiunto il grasp point
            obj.eTt = obj.wTe \ wTo;      % ATTENZIONE: i nomi eTt / wTe sono ipotesi
            obj.updateKinematics();       % ricalcola wTt e wJt con il nuovo tool frame
        end
        
    end
end