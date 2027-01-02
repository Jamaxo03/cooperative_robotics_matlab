classdef TaskAlignmentNodule< Task
    %TASKHORIZONTALATTITUDE Summary of this class goes here
    %   Detailed explanation goes here

    properties
        feedbackGain = 3          % Proportional gain 
        maxVelocity = 0.2   % Maximum absolute component of the reference [rad/s].
        theta = 0
    end

    methods
        function updateReference(obj, robot)
            %UPDATEREFERENCE Build a bounded world-frame position feedback velocity.
            %
            % Input:
            %   robot - UvmsModel
            %
            % Output:
            %   None. Updates obj.xdotbar.
 
            d = robot.wTg(1:3,4) - robot.wTv(1:3,4);
            d_h = [d(1); d(2); 0];
            if (norm(d_h) < 0.001)
                obj.theta = 0;
            else
                a = atan2(d_h(2), d_h(1));
                b = atan2(robot.wTv(2,1), robot.wTv(1,1));
                obj.theta = a - b;

                if (obj.theta > pi)
                    obj.theta = obj.theta - 2*pi;
                elseif(obj.theta < -pi)
                    obj.theta = obj.theta + 2*pi;
                end
            end

            obj.xdotbar = Saturate(obj.feedbackGain * (0 - obj.theta), obj.maxVelocity);
        end

        function updateJacobian(obj, robot)
            %UPDATEJACOBIAN Map the UVMS velocity to world-frame vehicle translation.
            %
            % Input:
            %   robot - UvmsModel 
            %
            % Output:
            %   None. Updates obj.J, a [1x13] matrix with columns ordered as [seven arm joints, vehicle linear velocity, vehicle angular velocity].

            Jt_a = zeros(1,7);

            
            % Distanza orizzontale veicolo-nodulo, proiettata nel mondo
            d = robot.wTg(1:3,4) - robot.wTv(1:3,4);
            d_h = [d(1); d(2); 0];

            if norm(d_h) < 0.001
                Jt_v = zeros(1,3);      % direzione non definita sopra il nodulo
            else
                Jt_v = -[0 0 1] * skew(d_h) * robot.wTv(1:3,1:3) / norm(d_h)^2;
            end

            Jt_omega = -[0 0 1] * robot.wTv(1:3,1:3);

            obj.J = [Jt_a Jt_v Jt_omega];

        end

        function updateActivation(obj, robot)
            %UPDATEACTIVATION Keep all three position components fully active.
            %
            % Input:
            %   robot - UvmsModel (unused; retained for the common Task API).
            %
            % Output:
            %   None. Sets obj.A to an increasing bell shaped function
            %
            obj.A = 1;
        end
    end
end