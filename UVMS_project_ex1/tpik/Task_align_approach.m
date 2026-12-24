classdef Task_align_approach < Task
    % Allinea il veicolo al nodulo e lo porta alla distanza orizzontale voluta
    properties
        gainTheta = 0.5;
        gainDistance = 0.5;
        targetDistance = 1.5;   % [m] da tarare sul workspace del braccio
        theta = inf;            % errore di allineamento [rad], letto dal main
        err = inf;              % errore di distanza [m], letto dal main
    end

    methods
        function updateReference(obj, robot)
            obj.compute(robot);
            obj.xdotbar = [-obj.gainTheta * obj.theta;
                            obj.gainDistance * obj.err];
        end

        function updateJacobian(obj, robot)
            [n, rho, R] = obj.compute(robot);
            kxn = [-n(2); n(1); 0];
            J_theta = [zeros(1,7), -(kxn' * R)/rho, -R(3,:)];
            J_dist  = [zeros(1,7), -n' * R, zeros(1,3)];
            obj.J = [J_theta; J_dist];
        end

        function updateActivation(obj, robot)
            obj.A = eye(2);
        end
    end

    methods (Access = private)
        function [n, rho, R] = compute(obj, robot)
            R = robot.wTv(1:3,1:3);
            d = robot.wTg(1:3,4) - robot.wTv(1:3,4);   % veicolo -> nodulo (mondo)
            d(3) = 0;                                  % proiezione orizzontale
            dist = norm(d);
            rho = max(dist, 1e-3);                     % evita divisioni per zero
            n = d / rho;
            i = R(:,1);                                % asse x veicolo nel mondo
            obj.theta = atan2(i(1)*n(2) - i(2)*n(1), i(1)*n(1) + i(2)*n(2));
            obj.err = obj.targetDistance - dist;
        end
    end
end