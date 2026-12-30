function PlotMission(sig, logger, tSwitch, taskNames, taskMinAltitude, taskDistance, zDesired)
    %PLOTMISSION Plots for points 1.2, 1.3 and 1.4 of the assignment.
    %
    % sig     - struct with t, altitude, z, theta, d, all [1xN]
    % tSwitch - [1x3] start time of alignment, landing and grasp (NaN if not reached)

    plotActivations(logger, tSwitch, taskNames);
    plotAltitude(sig, tSwitch, taskMinAltitude, zDesired);
    plotAlignment(sig, tSwitch, taskDistance);
end

%% 1.2 Activation functions
function plotActivations(logger, tSwitch, taskNames)
    t = logger.t(2:end);                      % the first column is never written
    T = numel(logger.task_set);

    figure('Name', '1.2 Activations', 'Position', [100 50 900 900]);
    layout = tiledlayout(T, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    for k = 1:T
        m = size(logger.task_set{k}.A, 1);
        a = reshape(logger.a(1:m, 2:end, k), m, []);

        nexttile;
        if all(abs(a - a(1,:)) < 1e-9, 'all')
            plot(t, a(1,:), 'LineWidth', 1.4);      % equal components: one curve
        else
            plot(t, a', 'LineWidth', 1.2);
            legend("component " + (1:m), 'Location', 'eastoutside', 'AutoUpdate', 'off');
        end
        grid on; xlim([0 t(end)]); ylim([-0.05 1.05]);
        title(taskNames(k));
        drawActions(tSwitch, k == 1);
    end
    xlabel(layout, 't [s]');
    ylabel(layout, 'activation [-]');
end

%% 1.3 Altitude and depth
function plotAltitude(sig, tSwitch, taskMinAltitude, zDesired)
    tEnd  = sig.t(end);
    tNav  = valueOr(tSwitch(1), tEnd);        % the desired depth is tracked only until here
    
    hMin  = taskMinAltitude.distMax;
    hAct  = hMin + taskMinAltitude.delta;

    figure('Name', '1.3 Altitude', 'Position', [120 100 900 420]);
    plot(sig.t, sig.altitude, 'LineWidth', 1.5); hold on; grid on;
    plot([0 tNav], [hMin hMin], '--r', 'LineWidth', 1.2);
    plot([0 tNav], [hAct hAct], '--', 'Color', [0.9 0.6 0], 'LineWidth', 1.2);
    legend('altitude', sprintf('minimum, A = 1 (%.1f m)', hMin), ...
           sprintf('activation start, A = 0 (%.1f m)', hAct), 'AutoUpdate', 'off');
    xlim([0 tEnd]); xlabel('t [s]'); ylabel('altitude [m]');
    title(sprintf('Vehicle altitude (minimum before landing: %.2f m)', min(sig.altitude(sig.t <= tNav))));
    drawActions(tSwitch, true);

    figure('Name', '1.3 Depth', 'Position', [140 150 900 420]);
    plot(sig.t, sig.z, 'LineWidth', 1.5); hold on; grid on;
    plot([0 tNav], [zDesired zDesired], '--r', 'LineWidth', 1.2);
    legend('z', 'desired z (navigation)', 'AutoUpdate', 'off');
    xlim([0 tEnd]); xlabel('t [s]'); ylabel('z [m]');
    title('Vehicle depth, world frame');
    drawActions(tSwitch, true);
end

%% 1.4 Alignment completed before landing
function plotAlignment(sig, tSwitch, taskDistance)
    thetaOk = 0.05;                           % threshold used to start the landing [rad]
    tEnd = sig.t(end);

    figure('Name', '1.4 Alignment', 'Position', [160 60 900 800]);
    layout = tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    nexttile;
    plot(sig.t, sig.theta, 'LineWidth', 1.5); grid on; xlim([0 tEnd]);
    yline( thetaOk, '--r');
    yline(-thetaOk, '--r');
    ylabel('\theta [rad]');
    k = find(sig.t >= tSwitch(2), 1);         % empty if the grasp has not started
    if isempty(k)
        title('Misalignment to the nodule');
    else
        title(sprintf('Misalignment to the nodule (at touchdown: %.1e rad)', sig.theta(k)));
    end
    drawActions(tSwitch, true);

    nexttile;
    plot(sig.t, sig.d, 'LineWidth', 1.5); grid on; xlim([0 tEnd]);
    yline(taskDistance.d_min, '--r', 'd_{min}', 'LabelVerticalAlignment', 'bottom');
    yline(taskDistance.d_max, '--r', 'd_{max}');
    ylabel('d [m]'); title('Horizontal distance to the nodule');
    drawActions(tSwitch, false);

    nexttile;
    plot(sig.t, sig.altitude, 'LineWidth', 1.5); grid on; xlim([0 tEnd]);
    ylabel('altitude [m]'); title('Vehicle altitude');
    drawActions(tSwitch, false);

    xlabel(layout, 't [s]');
    % The descent is allowed (g > 0) only when theta and d are both within their limits
    kd = find(sig.t >= tSwitch(1) & abs(sig.theta) < thetaOk & ...
          sig.d > taskDistance.d_min & sig.d < taskDistance.d_max, 1);
    if ~isempty(kd)
        for i = 1:3
            xline(nexttile(i), sig.t(kd), '-.', 'descent enabled', 'Color', [0 0.5 0], 'LineWidth', 1.2);
        end
    end
end

%% Helpers
function drawActions(tSwitch, showLabels)
    names = ["landing", "grasp"];
    for i = 1:numel(tSwitch)
        if isnan(tSwitch(i)), continue; end
        h = xline(tSwitch(i), '--k', 'HandleVisibility', 'off');
        if showLabels, h.Label = names(i); end
    end
end

function v = valueOr(v, default)
    if isnan(v), v = default; end
end