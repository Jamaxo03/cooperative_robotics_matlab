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
dt       = 0.005;
endTime  = 65;

% UvmsModel owns state and kinematics; UvmsSim updates that shared handle.
robotModel = UvmsModel();
sim = UvmsSim(dt, robotModel, endTime);

% Unity is used only as viewer/sensor endpoint; it is not the simulator.
%unity = UnityInterface("192.168.64.2");
unity = UnityInterface("127.0.0.1");

%% Define one action as a strict-priority stack of tasks
% The first cell is the highest-priority task. Add safety tasks before the action objective when extending this exercise (for example, joint limits).
taskVehicleTotal = TaskVehicleTotal();
taskMinAltitude = TaskAltitude(2, "inequality");
taskHorizontalAttitude = TaskHorizontalAttitude();
safe_waypoint_navigation_action = {taskMinAltitude, taskHorizontalAttitude, taskVehicleTotal};

taskAlignment = TaskAlignmentNodule();
taskDistance = TaskDistanceNodule(1.5, 1.2, 0.1);

align_and_min_distance_action = {taskMinAltitude, taskHorizontalAttitude, taskAlignment, taskDistance};

taskLand = TaskLand(taskAlignment, taskDistance);
landing_action = {taskHorizontalAttitude, taskAlignment, taskDistance, taskLand};

taskTool = TaskTool();
taskStop = TaskStop();

grasp_action = {taskStop, taskTool};

UnifiedAction = {taskMinAltitude, taskStop, taskHorizontalAttitude, taskAlignment, taskDistance, taskLand, taskVehicleTotal, taskTool};

actionManager = ActionManager_assignment(robotModel);
actionManager.addAction("safe_navigation_action", safe_waypoint_navigation_action);
actionManager.addAction("align_and_min_distance", align_and_min_distance_action);
actionManager.addAction("landing_action", landing_action);
actionManager.addAction("grasp_action", grasp_action);

actionManager.setUnifiedList(UnifiedAction, 3);
actionManager.setCurrentAction("safe_navigation_action", sim.time);

task_set = UnifiedAction;

%% Set desired poses
% Positions are in metres and orientations are [roll pitch yaw] in radians. Both poses are expressed in the inertial/world frame.
w_arm_goal_position = [12.2025, 37.3748, -39.8860]';
w_arm_goal_orientation = [0, pi, pi/2];
w_vehicle_goal_position = [10.5 37.5 -38]';
w_vehicle_goal_orientation = [0, -0.06, 0.5];

% Store the goals as homogeneous transforms in the shared model.
robotModel.setGoal(w_arm_goal_position, w_arm_goal_orientation, w_vehicle_goal_position, w_vehicle_goal_orientation);

% Preallocate one column for the initial state plus all integration steps.
logger = SimulationLogger(ceil(endTime/dt)+1, robotModel, task_set);

%% Run the closed-loop kinematic simulation
tic
phase = 1;
N = sim.maxSteps;
sig = struct('t', NaN(1,N), 'altitude', NaN(1,N), 'z', NaN(1,N), 'theta', NaN(1,N), 'd', NaN(1,N));
tSwitch = NaN(1,3);     % inizio di allineamento, atterraggio, presa

for step = 1:sim.maxSteps
    % Read the newest sensor sample. If none is available, the interface keeps the previous altitude value.
    robotModel.altitude = unity.receiveAltitude(robotModel);

    % Update every task and solve the current strict-priority hierarchy.
    [v_nu, q_dot] = actionManager.computeICAT(robotModel, sim.time);

    % Integrate arm and vehicle velocities, then refresh all transforms.
    sim.step(v_nu, q_dot);

    % Send the state after integration so the viewer displays the new sample.
    unity.send(robotModel);

    % Store state, task references and activations at the current sample.
    logger.update(sim.time, sim.loopCounter);
    sig.t(step)        = sim.time;
    sig.altitude(step) = robotModel.altitude;
    sig.z(step)        = robotModel.eta(3);
    sig.theta(step)    = taskAlignment.theta;
    sig.d(step)        = taskDistance.d;

    % Print a compact status update approximately once per simulated second.
    if mod(sim.loopCounter, round(1 / sim.dt)) == 0
        fprintf('t = %.2f s\n', sim.time);
        fprintf('alt = %.2f m\n', robotModel.altitude);
        fprintf('theta = %.2f rad\n', taskAlignment.theta);
        fprintf('dist = %.2f m\n', taskDistance.d);
    end

    if phase == 1
        errXY  = norm(robotModel.eta(1:2) - w_vehicle_goal_position(1:2));
        errYaw = abs(robotModel.eta(6) - w_vehicle_goal_orientation(3));
        
        if errXY < 0.1 && errYaw < 0.05

            actionManager.setCurrentAction("align_and_min_distance", sim.time);
            fprintf('transizione numero 1 fatta\n');
            tSwitch(1) = sim.time;

            phase = 2;
        end
    end

    if (phase == 2 && (norm(taskAlignment.theta) < 0.05) && (taskDistance.d_min < taskDistance.d) && (taskDistance.d < taskDistance.d_max))

        actionManager.setCurrentAction("landing_action", sim.time);
        fprintf('transizione numero 2 fatta\n');
        tSwitch(2) = sim.time;

        phase = 3;
    end

    if phase == 3 && (taskLand.g > 0) && (robotModel.altitude < 0.01)

        actionManager.setCurrentAction("grasp_action", sim.time);
        fprintf('transizione numero 3 fatta\n');

        taskStop.updateTransform(robotModel);
        tSwitch(3) = sim.time;

        phase = 4;
    end

    if phase == 4
        [angErr, linErr] = CartesianError(robotModel.wTg, robotModel.wTt);
        if norm(linErr) < 0.01 && norm(angErr) < 0.02
            fprintf('finito tutto: t = %.2f s\n', sim.time);
            phase = 5;
        end
    
    end

    % Busy-wait until one sample period has elapsed when real-time playback is desired. 
    % Remove this call to execute the simulation as fast as possible.
    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();
% stesso ordine di UnifiedAction
taskNames = ["Minimum altitude", "Vehicle stop", "Horizontal attitude", "Alignment to nodule", ...
             "Distance to nodule", "Landing", "Vehicle pose", "Tool pose"];
PlotMission(sig, logger, tSwitch, taskNames, taskMinAltitude, taskDistance, w_vehicle_goal_position(3));

% Explicit deletion closes UDP sockets before the script terminates.
delete(unity);