%% PARABOLA ground station - live ballistic parabola monitor
% Reads ground/telemetry.json written by parabola_ground_node.py and updates
% a 3-DOF parabola prediction in real time.  The script returns immediately;
% a MATLAB timer keeps the figure updating.

clear parabolaTimer;
clc;

thisFile = mfilename('fullpath');
groundDir = fileparts(fileparts(thisFile));
jsonPath = fullfile(groundDir, 'telemetry.json');

fig = uifigure('Name', 'PARABOLA Ground Station - Live Ballistic Solution', ...
    'Position', [80 80 1180 720], 'Color', [0.05 0.07 0.10]);

main = uigridlayout(fig, [2 2]);
main.RowHeight = {48, '1x'};
main.ColumnWidth = {'1.15x', '1x'};
main.BackgroundColor = [0.05 0.07 0.10];
main.Padding = [10 10 10 10];
main.RowSpacing = 8;
main.ColumnSpacing = 10;

titleLabel = uilabel(main, ...
    'Text', 'PARABOLA  |  FIXED-WING  PAYLOAD  BALLISTIC  SOLUTION', ...
    'FontSize', 22, 'FontWeight', 'bold', 'FontColor', [0.90 0.96 1.00]);
titleLabel.Layout.Row = 1;
titleLabel.Layout.Column = [1 2];

sideAx = uiaxes(main);
sideAx.Layout.Row = 2;
sideAx.Layout.Column = 1;
sideAx.Color = [0.07 0.09 0.13];
sideAx.XColor = [0.72 0.80 0.88];
sideAx.YColor = [0.72 0.80 0.88];
sideAx.GridColor = [0.25 0.31 0.38];
sideAx.GridAlpha = 0.55;
sideAx.Box = 'on';
hold(sideAx, 'on');
grid(sideAx, 'on');
xlabel(sideAx, 'Along-track distance from aircraft (m)');
ylabel(sideAx, 'Altitude (m)');
title(sideAx, 'Release parabola (side view)', 'Color', [0.85 0.92 1.00]);
sideGround = plot(sideAx, [0 100], [0 0], '-', 'Color', [0.35 0.40 0.46], 'LineWidth', 2);
sideParabola = plot(sideAx, [0 1], [0 0], '-', 'Color', [1.00 0.62 0.15], 'LineWidth', 3);
sideAircraft = plot(sideAx, 0, 0, '^', 'MarkerSize', 13, ...
    'MarkerFaceColor', [0.25 0.75 1.00], 'MarkerEdgeColor', [0.85 0.95 1.00]);
sideTarget = plot(sideAx, 0, 0, 's', 'MarkerSize', 12, ...
    'MarkerFaceColor', [0.20 0.90 0.45], 'MarkerEdgeColor', [0.85 1.00 0.90]);
sideImpact = plot(sideAx, 0, 0, 'x', 'MarkerSize', 13, ...
    'Color', [1.00 0.30 0.30], 'LineWidth', 2.5);
sideRelease = plot(sideAx, 0, 0, 'o', 'MarkerSize', 8, ...
    'MarkerFaceColor', [1.00 0.85 0.20], 'MarkerEdgeColor', [1.00 0.95 0.60]);
sideText = text(sideAx, 0.02, 0.95, 'waiting for telemetry...', ...
    'Units', 'normalized', 'Color', [0.85 0.92 1.00], 'FontSize', 12, ...
    'VerticalAlignment', 'top', 'FontName', 'Consolas');

topAx = uiaxes(main);
topAx.Layout.Row = 2;
topAx.Layout.Column = 2;
topAx.Color = [0.07 0.09 0.13];
topAx.XColor = [0.72 0.80 0.88];
topAx.YColor = [0.72 0.80 0.88];
topAx.GridColor = [0.25 0.31 0.38];
topAx.GridAlpha = 0.55;
topAx.Box = 'on';
hold(topAx, 'on');
grid(topAx, 'on');
axis(topAx, 'normal');
xlabel(topAx, 'Along-track / north (m)');
ylabel(topAx, 'Cross-track / east (m)');
title(topAx, 'Ground track and impact point', 'Color', [0.85 0.92 1.00]);
topPath = plot(topAx, [0 1], [0 0], '-', 'Color', [0.25 0.75 1.00], 'LineWidth', 2);
topTarget = plot(topAx, 0, 0, 's', 'MarkerSize', 11, ...
    'MarkerFaceColor', [0.20 0.90 0.45], 'MarkerEdgeColor', [0.85 1.00 0.90]);
topImpact = plot(topAx, 0, 0, 'x', 'MarkerSize', 12, ...
    'Color', [1.00 0.30 0.30], 'LineWidth', 2.5);
topAircraft = plot(topAx, 0, 0, '^', 'MarkerSize', 12, ...
    'MarkerFaceColor', [0.25 0.75 1.00], 'MarkerEdgeColor', [0.85 0.95 1.00]);
topText = text(topAx, 0.02, 0.05, '', 'Units', 'normalized', ...
    'Color', [0.85 0.92 1.00], 'FontSize', 11, 'FontName', 'Consolas', ...
    'VerticalAlignment', 'bottom');

handles = struct();
handles.jsonPath = jsonPath;
handles.fig = fig;
handles.sideAx = sideAx;
handles.sideGround = sideGround;
handles.sideParabola = sideParabola;
handles.sideAircraft = sideAircraft;
handles.sideTarget = sideTarget;
handles.sideImpact = sideImpact;
handles.sideRelease = sideRelease;
handles.sideText = sideText;
handles.topAx = topAx;
handles.topPath = topPath;
handles.topTarget = topTarget;
handles.topImpact = topImpact;
handles.topAircraft = topAircraft;
handles.topText = topText;
handles.lastStamp = 0;

parabolaTimer = timer( ...
    'ExecutionMode', 'fixedRate', ...
    'Period', 0.2, ...
    'BusyMode', 'drop', ...
    'TimerFcn', @(~, ~) parabola_timer_tick(handles));
start(parabolaTimer);
assignin('base', 'parabolaTimer', parabolaTimer);

fprintf('PARABOLA live monitor started.\nTelemetry: %s\n', jsonPath);

function parabola_timer_tick(h)
    if ~isfile(h.jsonPath)
        return;
    end
    try
        raw = fileread(h.jsonPath);
        d = jsondecode(raw);
    catch
        return;
    end
    if ~isfield(d, 'stamp') || d.stamp == h.lastStamp
        return;
    end
    h.lastStamp = d.stamp;

    ac = d.aircraft;
    tg = d.target;
    bl = d.ballistic;

    hAC = max(ac.alt_m, 0.1);
    speed = max(ac.speed_mps, 0.1);
    reach = max(bl.reach_m, 0.1);
    yaw = ac.yaw_rad;
    cy = cos(yaw);
    sy = sin(yaw);

    % Target relative to the aircraft, expressed in along-track/cross-track.
    relN = tg.projected_north_m - ac.north_m;
    relE = tg.projected_east_m - ac.east_m;
    sTarget = relN * cy + relE * sy;
    cTarget = -relN * sy + relE * cy;

    relIK = bl.impact_north_m - ac.north_m;
    relIE = bl.impact_east_m - ac.east_m;
    sImpact = relIK * cy + relIE * sy;

    relRN = bl.release_north_m - ac.north_m;
    relRE = bl.release_east_m - ac.east_m;
    sRelease = relRN * cy + relRE * sy;

    % Side-view parabola z(s) = h * (1 - (s/reach)^2).
    s = linspace(0, reach, 120);
    z = hAC * (1 - (s ./ reach).^2);

    set(h.sideParabola, 'XData', s, 'YData', z);
    set(h.sideAircraft, 'XData', 0, 'YData', hAC);
    set(h.sideTarget, 'XData', sTarget, 'YData', 0);
    set(h.sideImpact, 'XData', sImpact, 'YData', 0);
    set(h.sideRelease, 'XData', sRelease, 'YData', 0);

    xLow = min([-20, sTarget - 25, sRelease - 25]);
    xHigh = max([reach + 25, sTarget + 25, 30]);
    xlim(h.sideAx, [xLow xHigh]);
    ylim(h.sideAx, [0 max(hAC * 1.18, 30)]);

    status = 'SEARCHING';
    if tg.detected
        status = 'TARGET LOCKED';
    end
    txt = sprintf(['ALT %5.1f m   GS %5.1f m/s   RANGE %5.1f m\n' ...
                   'T_FALL %4.2f s   REACH %5.1f m   MISS %5.1f m\n' ...
                   'RELEASE AHEAD %6.1f m   %s'], ...
                   hAC, speed, tg.range_m, bl.t_fall_s, bl.reach_m, ...
                   bl.miss_m, bl.release_ahead_m, status);
    set(h.sideText, 'String', txt);

    % Top view: along-track is x, cross-track is y.
    set(h.topPath, 'XData', [0 reach], 'YData', [0 0]);
    set(h.topAircraft, 'XData', 0, 'YData', 0);
    set(h.topTarget, 'XData', sTarget, 'YData', cTarget);
    set(h.topImpact, 'XData', sImpact, 'YData', 0);
    topLim = max([abs(sTarget), abs(cTarget), reach, 30]) * 1.15;
    xlim(h.topAx, [-0.15 * topLim, topLim]);
    crossLim = max(20, abs(cTarget) * 1.35);
    ylim(h.topAx, [-crossLim, crossLim]);
    set(h.topText, 'String', sprintf('MISS %.1f m   BEARING %.0f deg', ...
        bl.miss_m, tg.bearing_deg));

    drawnow limitrate;
end
