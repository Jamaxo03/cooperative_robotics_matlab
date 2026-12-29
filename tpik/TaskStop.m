classdef TaskStop < Task
    %TASKHORIZONTALATTITUDE Summary of this class goes here
    %   Detailed explanation goes here

    properties
        feedbackGain = 3          % Proportional gain 
        maxLinearVelocity = 1
        maxAngularVelocity = 1
        wTv_fixed = eye(4)
    end

    methods
        function obj = TaskStop()
            obj.isBinary = true;
        end
        
        function updateReference(obj, robot)
            %UPDATEREFERENCE Build a bounded world-frame position feedback velocity.
            %
            % Input:
            %   robot - UvmsModel
            %
            % Output:
            %   None. Updates obj.xdotbar.
 
            [angularError, linearError] = CartesianError(obj.wTv_fixed, robot.wTv);
            obj.xdotbar = obj.feedbackGain*[angularError; linearError];

            obj.xdotbar(1:3) = Saturate(obj.xdotbar(1:3), obj.maxAngularVelocity);
            obj.xdotbar(4:6) = Saturate(obj.xdotbar(4:6), obj.maxLinearVelocity);
        end

        function updateJacobian(obj, robot)
            %UPDATEJACOBIAN Map the UVMS velocity to world-frame vehicle translation.
            %
            % Input:
            %   robot - UvmsModel 
            %
            % Output:
            %   None. Updates obj.J, a [1x13] matrix with columns ordered as [seven arm joints, vehicle linear velocity, vehicle angular velocity].

            Jt_a = zeros(6,7);

            Jt_v = [zeros(3) robot.wTv(1:3,1:3); robot.wTv(1:3,1:3) zeros(3)];

            obj.J = [Jt_a Jt_v];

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
            obj.A = eye(6);
        end

        function updateTransform(obj, robot)
            obj.wTv_fixed = robot.wTv;
        end
    end
end