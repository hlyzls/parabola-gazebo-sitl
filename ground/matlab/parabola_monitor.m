%% PARABOLA ground station - live autonomous strike & ballistic monitor
% Reads ground/telemetry.json written by ground/parabola_mission.py at ~10 Hz
% and refreshes four views at 5 Hz:
%   1) side view: predicted release parabola, or measured release->impact drop
%   2) overview : planned Dubins strike route, release, aircraft, target, impact
%   3) accuracy : target-centred ENU error in cm with the 10 cm requirement ring
%   4) text     : phase/mode, target estimate error, plan, release, miss, LiDAR
%
% Run from MATLAB:
%   cd('D:/parabola/gazebo_sitl_ros2/ground/matlab'); parabola_monitor
% Stop:
%   stop(parabolaTimer); clear parabolaTimer; close all

clear parabolaTimer;
clc;

thisFile = mfilename('fullpath');
groundDir = fileparts(fileparts(thisFile));
jsonPath = fullfile(groundDir, 'telemetry.json');

% Ground-truth target coordinate in the local (north, east) frame (metres).
TRUE_N = 60.0;
TRUE_E = 120.0;

fig = uifigure('Name', 'PARABOLA Ground Station - Autonomous Strike Monitor', ...
    'Position', [40 40 1400 860], 'Color', [0.05 0.07 0.10]);

main = uigridlayout(fig, [3 2]);
main.RowHeight = {44, '1x', '1x'};
main.ColumnWidth = {'1.1x', '1x'};
main.BackgroundColor = [0.05 0.07 0.10];
main.Padding = [10 10 10 10];
main.RowSpacing = 8;
main.ColumnSpacing = 10;

titleLabel = uilabel(main, ...
    'Text', 'PARABOLA  |  AUTONOMOUS STRIKE  |  TARGET ESTIMATE / DUBINS ROUTE / IMPACT ACCURACY', ...
    'FontSize', 20, 'FontWeight', 'bold', 'FontColor', [0.90 0.96 1.00]);
titleLabel.Layout.Row = 1;
titleLabel.Layout.Column = [1 2];

axStyle = {'Color', [0.07 0.09 0.13], 'XColor', [0.72 0.80 0.88], ...
           'YColor', [0.72 0.80 0.88], 'GridColor', [0.25 0.31 0.38], ...
           'GridAlpha', 0.55, 'Box', 'on'};

% ------------------------------------------------------------------ side view
sideAx = uiaxes(main, axStyle{:});
sideAx.Layout.Row = 2;
sideAx.Layout.Column = 1;
hold(sideAx, 'on');
grid(sideAx, 'on');
xlabel(sideAx, 'Horizontal distance (m)');
ylabel(sideAx, 'Altitude (m)');
title(sideAx, 'Side view: live parabola / measured drop', 'Color', [0.85 0.92 1.00]);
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
sideText = text(sideAx, 0.98, 0.95, 'waiting for telemetry...', ...
    'Units', 'normalized', 'Color', [0.85 0.92 1.00], 'FontSize', 11, ...
    'VerticalAlignment', 'top', 'HorizontalAlignment', 'right', ...
    'FontName', 'Consolas', 'Interpreter', 'none');

% ------------------------------------------------------------------ overview
ovAx = uiaxes(main, axStyle{:});
ovAx.Layout.Row = 2;
ovAx.Layout.Column = 2;
hold(ovAx, 'on');
grid(ovAx, 'on');
xlabel(ovAx, 'East (m)');
ylabel(ovAx, 'North (m)');
title(ovAx, 'Mission overview: planned route / release / impact (E-N)', 'Color', [0.85 0.92 1.00]);
ovRoute = plot(ovAx, NaN, NaN, '-', 'Color', [1.00 0.62 0.15], 'LineWidth', 2.5);
ovFinal = plot(ovAx, NaN, NaN, '--', 'Color', [0.40 0.85 1.00], 'LineWidth', 1.5);
ovTarget = plot(ovAx, TRUE_E, TRUE_N, 's', 'MarkerSize', 12, ...
    'MarkerFaceColor', [0.20 0.90 0.45], 'MarkerEdgeColor', [0.85 1.00 0.90]);
ovEstTarget = plot(ovAx, NaN, NaN, 'd', 'MarkerSize', 10, ...
    'MarkerFaceColor', [1.00 0.85 0.20], 'MarkerEdgeColor', [0.30 0.25 0.00]);
ovRelease = plot(ovAx, NaN, NaN, 'o', 'MarkerSize', 9, ...
    'MarkerFaceColor', [1.00 0.60 0.20], 'MarkerEdgeColor', [1.00 0.90 0.65]);
ovImpact = plot(ovAx, NaN, NaN, 'x', 'MarkerSize', 13, ...
    'Color', [1.00 0.25 0.25], 'LineWidth', 2.5);
ovAircraft = plot(ovAx, NaN, NaN, '^', 'MarkerSize', 11, ...
    'MarkerFaceColor', [0.25 0.75 1.00], 'MarkerEdgeColor', [0.85 0.95 1.00]);
legend(ovAx, [ovRoute ovFinal ovTarget ovEstTarget ovRelease ovImpact ovAircraft], ...
    {'Planned Dubins route', 'Final leg', 'True target', 'Target estimate', ...
     'Release', 'Measured impact', 'Aircraft'}, ...
    'Location', 'best', 'TextColor', [0.82 0.88 0.94], 'Color', [0.06 0.08 0.11], ...
    'FontSize', 8);

% ------------------------------------------------------------------ accuracy
accAx = uiaxes(main, axStyle{:});
accAx.Layout.Row = 3;
accAx.Layout.Column = 1;
hold(accAx, 'on');
grid(accAx, 'on');
daspect(accAx, [1 1 1]);
xlabel(accAx, 'East error (cm)');
ylabel(accAx, 'North error (cm)');
title(accAx, 'Impact accuracy at true target (cm) - 10 cm requirement ring', ...
    'Color', [0.85 0.92 1.00]);
reqAng = linspace(0, 2*pi, 181);
accReqCircle = plot(accAx, 10*cos(reqAng), 10*sin(reqAng), '--', ...
    'Color', [0.30 0.90 0.55], 'LineWidth', 1.5);
accTarget = plot(accAx, 0, 0, 's', 'MarkerSize', 12, ...
    'MarkerFaceColor', [0.20 0.90 0.45], 'MarkerEdgeColor', [0.85 1.00 0.90]);
accEst = plot(accAx, NaN, NaN, 'd', 'MarkerSize', 10, ...
    'MarkerFaceColor', [1.00 0.85 0.20], 'MarkerEdgeColor', [0.30 0.25 0.00]);
accImpact = plot(accAx, NaN, NaN, 'x', 'MarkerSize', 14, ...
    'Color', [1.00 0.25 0.25], 'LineWidth', 2.5);
accMissLine = plot(accAx, [NaN NaN], [NaN NaN], '-', ...
    'Color', [1.00 0.35 0.35], 'LineWidth', 1.2);
accText = text(accAx, 0.03, 0.96, 'waiting for impact...', ...
    'Units', 'normalized', 'Color', [0.85 0.92 1.00], 'FontSize', 11, ...
    'VerticalAlignment', 'top', 'FontName', 'Consolas', 'Interpreter', 'none');
xlim(accAx, [-15 15]);
ylim(accAx, [-15 15]);

% ------------------------------------------------------------------ info panel
infoAx = uiaxes(main, 'Color', [0.07 0.09 0.13], 'XColor', 'none', 'YColor', 'none');
infoAx.Layout.Row = 3;
infoAx.Layout.Column = 2;
xlim(infoAx, [0 1]);
ylim(infoAx, [0 1]);
axis(infoAx, 'off');
title(infoAx, 'Mission telemetry', 'Color', [0.85 0.92 1.00]);
infoText = text(infoAx, 0.02, 0.97, 'waiting for telemetry...', ...
    'Units', 'normalized', 'Color', [0.80 0.92 1.00], 'FontSize', 11, ...
    'VerticalAlignment', 'top', 'FontName', 'Consolas', 'Interpreter', 'none');

sideAx.Toolbar.Visible = 'off';
ovAx.Toolbar.Visible = 'off';
accAx.Toolbar.Visible = 'off';
infoAx.Toolbar.Visible = 'off';

handles = struct();
handles.jsonPath = jsonPath;
handles.trueN = TRUE_N;
handles.trueE = TRUE_E;
handles.sideAx = sideAx;
handles.sideParabola = sideParabola;
handles.sideAircraft = sideAircraft;
handles.sideTarget = sideTarget;
handles.sideImpact = sideImpact;
handles.sideRelease = sideRelease;
handles.sideText = sideText;
handles.ovAx = ovAx;
handles.ovRoute = ovRoute;
handles.ovFinal = ovFinal;
handles.ovEstTarget = ovEstTarget;
handles.ovRelease = ovRelease;
handles.ovImpact = ovImpact;
handles.ovAircraft = ovAircraft;
handles.accAx = accAx;
handles.accEst = accEst;
handles.accImpact = accImpact;
handles.accMissLine = accMissLine;
handles.accText = accText;
handles.infoText = infoText;
handles.lastStamp = NaN;

parabolaTimer = timer( ...
    'ExecutionMode', 'fixedRate', ...
    'Period', 0.2, ...
    'BusyMode', 'drop', ...
    'TimerFcn', @(~, ~) parabola_timer_tick(handles));
start(parabolaTimer);
assignin('base', 'parabolaTimer', parabolaTimer);

% Paint one frame immediately (also makes the display usable if the timer
% callback is paused in a batch/debug session).
parabola_timer_tick(handles);

fprintf('PARABOLA autonomous strike monitor started.\nTelemetry: %s\n', jsonPath);

% =========================================================================
function parabola_timer_tick(h)
    if ~isfile(h.jsonPath)
        return;
    end
    try
        d = jsondecode(fileread(h.jsonPath));
    catch
        return;
    end
    if ~isstruct(d) || ~isfield(d, 'stamp') || ~isnumeric(d.stamp) || ~isfinite(d.stamp(1))
        return;
    end
    if ~isnan(h.lastStamp) && d.stamp(1) == h.lastStamp
        return;
    end
    h.lastStamp = d.stamp(1);

    ac = getStruct(d, 'aircraft');
    tg = getStruct(d, 'target');
    bl = getStruct(d, 'ballistic');
    ms = getStruct(d, 'mission');
    pl = getStruct(ms, 'payload');
    if isempty(fieldnames(pl))
        pl = getStruct(d, 'payload');
    end
    ld = getStruct(d, 'lidar');
    vd = getStruct(d, 'video');

    alt = max(numf(ac, 'alt_m', 0), 0.1);
    speed = max(numf(ac, 'speed_mps', 0), 0.0);
    yaw = numf(ac, 'yaw_rad', 0);
    acN = numf(ac, 'north_m', NaN);
    acE = numf(ac, 'east_m', NaN);
    cy = cos(yaw);
    sy = sin(yaw);

    phase = strf(ms, 'phase', '-');
    mode = strf(ms, 'mode', '-');

    estN = numf(ms, 'target_est_north_m', NaN);
    estE = numf(ms, 'target_est_east_m', NaN);
    hasEst = isfinite(estN) && isfinite(estE);
    estErr = numf(ms, 'target_est_error_m', NaN);
    nSamples = numf(ms, 'acquire_samples', 0);
    nUsed = numf(ms, 'acquire_samples_used', nSamples);
    spread = numf(ms, 'target_estimate_spread_m', NaN);

    relN = numf(ms, 'release_north_m', NaN);
    relE = numf(ms, 'release_east_m', NaN);
    relAlt = numf(ms, 'release_alt_m', NaN);
    hasRel = isfinite(relN) && isfinite(relE);

    impN = numf(ms, 'impact_north_m', NaN);
    impE = numf(ms, 'impact_east_m', NaN);
    hasImp = isfinite(impN) && isfinite(impE);
    missTrue = numf(ms, 'miss_true_m', NaN);
    missEst = numf(ms, 'miss_est_m', NaN);

    planHdg = numf(ms, 'planned_heading_deg', NaN);
    planMode = strf(ms, 'planned_mode', '-');
    planLen = numf(ms, 'planned_length_m', NaN);
    ipN = numf(ms, 'planned_ip_north_m', NaN);
    ipE = numf(ms, 'planned_ip_east_m', NaN);
    planRelN = numf(ms, 'planned_release_north_m', NaN);
    planRelE = numf(ms, 'planned_release_east_m', NaN);

    % ---------------------------------------------------------- side view
    if hasImp && hasRel && isfinite(relAlt)
        dropN = hypot(impN - relN, impE - relE);
        if dropN < 0.2
            dropN = max(numf(bl, 'reach_m', 30), 1.0);
        end
        dropH = max(relAlt - 0.05, 0.1);
        s = linspace(0, dropN, 120);
        z = dropH * (1 - (s ./ dropN).^2);
        set(h.sideParabola, 'XData', s, 'YData', z);
        set(h.sideRelease, 'XData', 0, 'YData', dropH);
        set(h.sideImpact, 'XData', dropN, 'YData', 0);
        set(h.sideAircraft, 'XData', NaN, 'YData', NaN);
        % Project true target onto the release->impact horizontal axis.
        vx = impE - relE; vy = impN - relN;
        vn = hypot(vx, vy);
        if vn > 1e-6
            sTar = ((h.trueE - relE) * vx + (h.trueN - relN) * vy) / vn;
        else
            sTar = dropN;
        end
        set(h.sideTarget, 'XData', sTar, 'YData', 0);
        tFall = numf(ms, 'fall_time_s', NaN);
        set(h.sideText, 'String', sprintf(['MEASURED DROP  (phase %s)\n' ...
            'release alt %.1f m  ->  ground distance %.1f m\n' ...
            'fall time %.3f s   range %.1f m'], ...
            phase, relAlt, dropN, tFall, dropN));
        xLo = min([-5, sTar - 10]);
        xHi = max([dropN + 10, sTar + 10, 20]);
        title(h.sideAx, 'Side view: measured release-to-impact drop', 'Color', [0.85 0.92 1.00]);
        yHi = max(dropH * 1.18, 5);
    else
        reach = max(numf(bl, 'reach_m', 0), 1.0);
        s = linspace(0, reach, 120);
        z = alt * (1 - (s ./ reach).^2);
        set(h.sideParabola, 'XData', s, 'YData', z);
        set(h.sideAircraft, 'XData', 0, 'YData', alt);
        set(h.sideRelease, 'XData', 0, 'YData', alt);
        relTN = numf(tg, 'projected_north_m', h.trueN) - acN;
        relTE = numf(tg, 'projected_east_m', h.trueE) - acE;
        sTar = relTN * cy + relTE * sy;
        relIN = numf(bl, 'impact_north_m', acN) - acN;
        relIE = numf(bl, 'impact_east_m', acE) - acE;
        sImp = relIN * cy + relIE * sy;
        relRN = numf(bl, 'release_north_m', acN) - acN;
        relRE = numf(bl, 'release_east_m', acE) - acE;
        sRel = relRN * cy + relRE * sy;
        set(h.sideTarget, 'XData', sTar, 'YData', 0);
        set(h.sideImpact, 'XData', sImp, 'YData', 0);
        set(h.sideRelease, 'XData', sRel, 'YData', 0);
        tFall = numf(bl, 't_fall_s', NaN);
        set(h.sideText, 'String', sprintf(['LIVE PREDICTION  (phase %s)\n' ...
            'ALT %.1f m   GS %.1f m/s   T_FALL %.2f s\n' ...
            'REACH %.1f m   predicted miss %.1f cm'], ...
            phase, alt, speed, tFall, reach, numf(bl, 'miss_m', NaN) * 100));
        xLo = min([-20, sTar - 25, sRel - 25]);
        xHi = max([reach + 25, sTar + 25, 30]);
        title(h.sideAx, 'Side view: live release parabola prediction', 'Color', [0.85 0.92 1.00]);
        yHi = max(alt * 1.18, 5);
    end
    if xHi <= xLo + 2
        xHi = xLo + 2;
    end
    xlim(h.sideAx, [xLo xHi]);
    ylim(h.sideAx, [0 yHi]);

    % ---------------------------------------------------------- overview
    route = [];
    if isfield(ms, 'planned_route') && isnumeric(ms.planned_route) && ~isempty(ms.planned_route)
        route = ms.planned_route;
        if size(route, 2) >= 2
            set(h.ovRoute, 'XData', route(:, 2), 'YData', route(:, 1));
        else
            route = [];
            set(h.ovRoute, 'XData', NaN, 'YData', NaN);
        end
    else
        set(h.ovRoute, 'XData', NaN, 'YData', NaN);
    end

    % Final leg: route end (IP) -> planned/actual release -> target.
    if hasEst
        tgtN = estN; tgtE = estE;
    else
        tgtN = h.trueN; tgtE = h.trueE;
    end
    if hasRel
        rN = relN; rE = relE;
    elseif isfinite(planRelN) && isfinite(planRelE)
        rN = planRelN; rE = planRelE;
    else
        rN = NaN; rE = NaN;
    end
    if isfinite(ipN) && isfinite(ipE) && isfinite(rN) && isfinite(rE)
        set(h.ovFinal, 'XData', [ipE rE tgtE], 'YData', [ipN rN tgtN]);
    elseif isfinite(rN) && isfinite(rE)
        set(h.ovFinal, 'XData', [rE tgtE], 'YData', [rN tgtN]);
    else
        set(h.ovFinal, 'XData', NaN, 'YData', NaN);
    end

    if hasEst
        set(h.ovEstTarget, 'XData', estE, 'YData', estN);
    else
        set(h.ovEstTarget, 'XData', NaN, 'YData', NaN);
    end
    if hasRel
        set(h.ovRelease, 'XData', relE, 'YData', relN);
    elseif isfinite(planRelE) && isfinite(planRelN)
        set(h.ovRelease, 'XData', planRelE, 'YData', planRelN);
    else
        set(h.ovRelease, 'XData', NaN, 'YData', NaN);
    end
    if hasImp
        set(h.ovImpact, 'XData', impE, 'YData', impN);
    else
        set(h.ovImpact, 'XData', NaN, 'YData', NaN);
    end
    if isfinite(acN) && isfinite(acE)
        set(h.ovAircraft, 'XData', acE, 'YData', acN);
    else
        set(h.ovAircraft, 'XData', NaN, 'YData', NaN);
    end

    ptsE = [h.trueE];
    ptsN = [h.trueN];
    if hasEst, ptsE(end+1) = estE; ptsN(end+1) = estN; end
    if hasRel, ptsE(end+1) = relE; ptsN(end+1) = relN; end
    if hasImp, ptsE(end+1) = impE; ptsN(end+1) = impN; end
    if isfinite(acE) && isfinite(acN), ptsE(end+1) = acE; ptsN(end+1) = acN; end
    if isfinite(ipE) && isfinite(ipN), ptsE(end+1) = ipE; ptsN(end+1) = ipN; end
    if isfinite(planRelE) && isfinite(planRelN)
        ptsE(end+1) = planRelE; ptsN(end+1) = planRelN;
    end
    if ~isempty(route)
        ptsE = [ptsE, route(:, 2)'];
        ptsN = [ptsN, route(:, 1)'];
    end
    ptsE = ptsE(isfinite(ptsE));
    ptsN = ptsN(isfinite(ptsN));
    if isempty(ptsE)
        ptsE = h.trueE; ptsN = h.trueN;
    end
    eLoTmp = min(ptsE) - 25; eHiTmp = max(ptsE) + 25;
    nLoTmp = min(ptsN) - 25; nHiTmp = max(ptsN) + 25;
    span = max(eHiTmp - eLoTmp, nHiTmp - nLoTmp);
    eMid = (eLoTmp + eHiTmp) / 2; nMid = (nLoTmp + nHiTmp) / 2;
    xlim(h.ovAx, [eMid - span/2, eMid + span/2]);
    ylim(h.ovAx, [nMid - span/2, nMid + span/2]);
    daspect(h.ovAx, [1 1 1]);

    % ---------------------------------------------------------- accuracy
    xVals = [0]; yVals = [0];
    if hasEst
        ex = (estE - h.trueE) * 100;
        ey = (estN - h.trueN) * 100;
        set(h.accEst, 'XData', ex, 'YData', ey);
        xVals(end+1) = ex; yVals(end+1) = ey;
    else
        set(h.accEst, 'XData', NaN, 'YData', NaN);
    end
    if hasImp
        ix = (impE - h.trueE) * 100;
        iy = (impN - h.trueN) * 100;
        set(h.accImpact, 'XData', ix, 'YData', iy);
        set(h.accMissLine, 'XData', [ix 0], 'YData', [iy 0]);
        xVals(end+1) = ix; yVals(end+1) = iy;
        if missTrue <= 0.10
            verdict = 'PASS  (miss < 10 cm)';
        else
            verdict = 'FAIL  (miss >= 10 cm)';
        end
        set(h.accText, 'String', sprintf(['miss_true = %.2f cm\n' ...
            'miss_est  = %.2f cm\n%s'], missTrue * 100, missEst * 100, verdict));
    else
        set(h.accImpact, 'XData', NaN, 'YData', NaN);
        set(h.accMissLine, 'XData', [NaN NaN], 'YData', [NaN NaN]);
        if hasEst && isfinite(estErr)
            set(h.accText, 'String', sprintf('impact pending\ntarget estimate error %.2f cm', estErr * 100));
        else
            set(h.accText, 'String', 'impact pending');
        end
    end
    lim = max([15, max(abs(xVals)) * 1.8, max(abs(yVals)) * 1.8]);
    lim = max(lim, 15);
    xlim(h.accAx, [-lim lim]);
    ylim(h.accAx, [-lim lim]);

    % ---------------------------------------------------------- info text
    if hasEst
        if isfinite(spread)
            estLine = sprintf('TARGET EST : (N %.3f, E %.3f) m  err %.2f cm  (%d/%d frames, spread %.2f cm)', ...
                estN, estE, estErr * 100, round(nUsed), round(nSamples), spread * 100);
        else
            estLine = sprintf('TARGET EST : (N %.3f, E %.3f) m  err %.2f cm  (%d frames)', ...
                estN, estE, estErr * 100, round(nSamples));
        end
        estErrTxt = sprintf('%.2f cm', estErr * 100);
    else
        estLine = 'TARGET EST : not locked yet';
        estErrTxt = '--';
    end
    if isfinite(planHdg)
        planLine = sprintf('PLAN       : hdg %.0f deg  %s  total %.1f m (final 120 m)', ...
            planHdg, planMode, planLen);
    else
        planLine = 'PLAN       : not planned yet';
    end
    if hasRel
        relLine = sprintf('RELEASE    : N %.3f  E %.3f  alt %.2f m  v (%.2f, %.2f) m/s', ...
            relN, relE, relAlt, numf(ms, 'release_vel_north_mps', NaN), ...
            numf(ms, 'release_vel_east_mps', NaN));
    else
        relLine = 'RELEASE    : pending';
    end
    if hasImp
        impLine = sprintf('IMPACT     : N %.3f  E %.3f  m   fall %.3f s (actual %.3f s)', ...
            impN, impE, numf(ms, 'fall_time_s', NaN), numf(ms, 'actual_fall_time_s', NaN));
        missLine = sprintf('MISS       : true %.2f cm   vs estimate %.2f cm   %s', ...
            missTrue * 100, missEst * 100, verdict);
    else
        impLine = 'IMPACT     : pending';
        missLine = sprintf('MISS       : target estimate error %s', estErrTxt);
    end
    payloadLine = sprintf('PAYLOAD    : released=%d   alt %.3f m   impact N %s E %s', ...
        double(logical(numf(pl, 'released', 0))), numf(pl, 'alt_m', NaN), ...
        numf_or_dash(pl, 'impact_north_m'), numf_or_dash(pl, 'impact_east_m'));
    acLine = sprintf('AIRCRAFT   : N %.1f  E %.1f  alt %.1f m  GS %.1f m/s  hdg %.0f deg', ...
        acN, acE, alt, speed, mod(rad2deg(yaw), 360));
    lidarLine = sprintf('LiDAR      : front %d pts / %.1f m   down %d pts / %.1f m', ...
        round(numf(ld, 'front_points', 0)), numf(ld, 'front_min_m', NaN), ...
        round(numf(ld, 'down_points', 0)), numf(ld, 'down_min_m', NaN));
    videoLine = sprintf('VIDEO      : %.1f fps -> UDP %d', ...
        numf(vd, 'fps', NaN), round(numf(vd, 'qgc_port', 5602)));
    truthLine = sprintf('TARGET GT  : true (N %.1f, E %.1f) m   accept <= 10.0 cm', ...
        h.trueN, h.trueE);
    info = sprintf(['%s\n%s\n\n%s\n%s\n%s\n%s\n%s\n\n' ...
        '%s\n%s\n%s\n%s\nSTATUS     : PHASE %s   MODE %s'], ...
        estLine, planLine, relLine, impLine, missLine, ...
        payloadLine, acLine, lidarLine, videoLine, truthLine, ...
        sprintf('ROUTE      : planned IP N %s  E %s', ...
            numf_or_dash(ms, 'planned_ip_north_m'), numf_or_dash(ms, 'planned_ip_east_m')), ...
        phase, mode);
    set(h.infoText, 'String', info);

    drawnow limitrate;
end

function s = getStruct(parent, name)
    s = struct();
    if isstruct(parent) && isfield(parent, name) && isstruct(parent.(name))
        s = parent.(name);
    end
end

function v = numf(s, name, default)
    v = default;
    if isstruct(s) && isfield(s, name)
        x = s.(name);
        if (isnumeric(x) || islogical(x)) && ~isempty(x) && isscalar(x) && isfinite(double(x))
            v = double(x);
        end
    end
end

function s = strf(s, name, default)
    if isstruct(s) && isfield(s, name)
        x = s.(name);
        if ischar(x)
            s = x;
            return;
        elseif isstring(x) && isscalar(x)
            s = char(x);
            return;
        end
    end
    s = default;
end

function s = numf_or_dash(st, name)
    v = numf(st, name, NaN);
    if isfinite(v)
        s = sprintf('%.3f', v);
    else
        s = '--';
    end
end
