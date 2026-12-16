classdef TaskLand < Task
    % The task controls the vehicle in order to make it land

    properties
        feedbackGain = 0.5;
        alignTask = 0;
        distTask = 0;
        g = 0;
        gate_d = 0;
        gate_theta = 0;
    end

    methods

        function obj = TaskLand(alignTask, distTask)   % constructor
        obj.alignTask = alignTask;
        obj.distTask  = distTask;
    end

        function updateReference(obj, robot)
            %UPDATEREFERENCE Build a bounded Cartesian feedback velocity.
            
            if isnan(robot.altitude)
                obj.g = 0;
                obj.xdotbar = 0;                         % no measurement yet: request nothing
                return
            end

            % Alignment gate: 1 for |theta| <= 0.03, smooth to 0 at |theta| = 0.05
            obj.gate_theta = DecreasingBellShapedFunction(0.03, 0.05, 0, 1, abs(obj.alignTask.theta));
        
            % Distance gate: 1 - (activation of the distance inequality), reusing its parameters
            dT = obj.distTask;
            aDist = DecreasingBellShapedFunction(dT.d_min, dT.d_min + dT.delta, 0, 1, dT.d) + IncreasingBellShapedFunction(dT.d_max - dT.delta, dT.d_max, 0, 1, dT.d);
            obj.gate_d = 1 - aDist;

            % Total gate
            obj.g = obj.gate_d * obj.gate_theta;
            % Compute reference
            obj.xdotbar = obj.g * Saturate(obj.feedbackGain*(0  - robot.altitude), 0.5);
        end

        function updateJacobian(obj, robot)
            %UPDATEJACOBIAN Build the tool Jacobian vehicle motion.
            
            % Theta_dot = n' * omega
            wRv = robot.wTv(1:3, 1:3);
            obj.J = [zeros(1,7), [0, 0, 1] * wRv, zeros(1,3)];
        end

        function updateActivation(obj, robot)
            %UPDATEACTIVATION.
            if isnan(robot.altitude)
                obj.A = 0;                       % no measurement: task off
            else
                obj.A = 1;
            end
        end
    end
end