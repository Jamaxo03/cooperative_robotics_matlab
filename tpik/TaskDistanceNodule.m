classdef TaskDistanceNodule< Task
    %TASKHORIZONTALATTITUDE Summary of this class goes here
    %   Detailed explanation goes here

    properties
        feedbackGain = 3          % Proportional gain 
        maxVelocity = 0.2 % Maximum absolute component of the reference [rad/s].
        r_h = zeros(3,1)
        d = 0
        d_max
        d_min
        delta
    end

    methods
        function obj = TaskDistanceNodule(d_max, d_min, delta)
            obj.d_max = d_max;
            obj.d_min = d_min;
            obj.delta = delta;
        end
        function updateReference(obj, robot)
            %UPDATEREFERENCE Build a bounded world-frame position feedback velocity.
            %
            % Input:
            %   robot - UvmsModel
            %
            % Output:
            %   None. Updates obj.xdotbar.
 
            r = robot.wTg(1:3,4) - robot.wTv(1:3,4);
            obj.r_h = [r(1); r(2); 0];
            obj.d = norm(obj.r_h);
            obj.xdotbar = Saturate(obj.feedbackGain * (((obj.d_max + obj.d_min)/2) - obj.d) , obj.maxVelocity);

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
            if (norm(obj.r_h) < 0.001)
                Jt_v = zeros(1,3);
              
            else
                n_h = obj.r_h / norm(obj.r_h);
                Jt_v = -n_h' * robot.wTv(1:3,1:3);
            end
  
            Jt_omega = zeros(1,3);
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
            A = IncreasingBellShapedFunction(obj.d_max - obj.delta, obj.d_max, 0, 1, obj.d);
            B = DecreasingBellShapedFunction(obj.d_min, obj.d_min + obj.delta, 0, 1, obj.d);
            obj.A = A + B;
                                                          
        end
    end
end