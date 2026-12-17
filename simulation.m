% roomPerimeterCal.m
% Follows the right wall and turns LEFT (counterclockwise) at each front wall.
% It never turns right. If the right wall disappears, it keeps driving straight.
%
%   DISTANCE MODEL calibration (front range sensor): drives short segments toward a
%   wall and fits   distance = v*T + b   (polyfit, remove the largest residuals,
%   re-fit). v is the real speed and b absorbs start-up lag and coasting.
%
%   During the run, a scale factor kScale keeps correcting the model whenever the
%   front wall is in view (measured movement / modeled movement).
%
% The gyro is used only for the left turns.

clear; clc;

replotOnly = false;   % true: do not connect to the car, just redraw from roomResult.mat
if replotOnly
    plotRoom();
    return;
end

%% Settings from wallFollowRight.m
carIP           = "192.168.4.1";
targetDist      = 15;
Kp              = 1.25;
baseSpeed       = 60;
maxSteer        = 60;
maxErr          = 10;
maxValidDist    = 1.5*targetDist;
minSafeDist     = 0.4*targetDist;
rightPanAngle   = 5;
forwardPanAngle = 105;
loopDt          = 0.05;
samplesPerRead  = 3;
watchdogMs      = 1000;

%% Front check settings
frontStopDist   = 15;
frontTolerance  = 2;
frontMaxValid   = 300;
frontSamples    = 5;
maxBadFront     = 3;
servoSettle     = 0.6;
maxRunTime      = 300;
segmentFraction = 0.5;
minSegment      = 0.2;
maxSegment      = 1.5;
vNominal = (baseSpeed + 1.73) / 3.0207;   % cm/s, starting guess before calibration

%% Room mapping settings
maxLegs      = 4;
maxBlindDist = 600;
blindSegment = 1.0;
frontGate    = 20;

%% Calibration settings
doCalibration = true;            % run the distance calibration at the start
useSavedCal   = false;           % true: skip calibration and load calFile instead
calFile       = 'driveCal.mat';
calSegments   = [0.4 0.8 1.2 0.6 1.0 0.5 0.9 0.7 1.1 0.45];  % drive times (s)

%% Turn settings
turnAngle       = 90;
turnSpeed       = 80;
turnWheelSign   = -1;
turnMargin      = 3;
turnTimeout     = 6;
imuField        = "gyro(3)";
imuMode         = "rate";
gyroScale       = 1/131;
gyroBiasSamples = 20;

%% Pack settings for the helper functions
p.targetDist = targetDist;     p.Kp = Kp;
p.baseSpeed = baseSpeed;       p.maxSteer = maxSteer;
p.maxErr = maxErr;             p.maxValidDist = maxValidDist;
p.minSafeDist = minSafeDist;   p.rightPanAngle = rightPanAngle;
p.forwardPanAngle = forwardPanAngle;
p.loopDt = loopDt;             p.samplesPerRead = samplesPerRead;
p.servoSettle = servoSettle;   p.frontMaxValid = frontMaxValid;
p.frontSamples = frontSamples;

tc.angle = turnAngle;          tc.speed = turnSpeed;
tc.margin = turnMargin;        tc.timeout = turnTimeout;
tc.imuField = imuField;        tc.imuMode = imuMode;
tc.gyroScale = gyroScale;      tc.biasSamples = gyroBiasSamples;
tc.wheelSign = turnWheelSign;

%% Connect
car = ElegooRobotCar(carIP);
car.setWatchdog(watchdogMs);
cleanup = onCleanup(@() safeStop(car));

car.pan(rightPanAngle);
pause(servoSettle);

disp('Raw readDistance response:');
disp(car.readDistance());
try
    disp('Raw readIMU response:');
    disp(car.readIMU());
catch
    disp('readIMU failed. The turns need it, so check the call before running.');
end

%% Calibration
cal.v = vNominal;  cal.b = 0;

if useSavedCal && isfile(calFile)
    S = load(calFile, 'cal');
    cal = S.cal;
    fprintf('Loaded calibration: v = %.2f cm/s, b = %.2f cm\n', cal.v, cal.b);
elseif doCalibration
    disp(' ');
    disp('--- Calibration: distance model ---');
    input('Point the car at a wall 150 cm or more away (within sensor range), then press Enter... ', 's');
    [cal2, okB] = calibrateSpeed(car, p, vNominal, calSegments);
    if okB
        cal = cal2;
    else
        disp('Distance calibration failed, using the nominal speed model.');
    end
    save(calFile, 'cal');
    fprintf('Calibration saved to %s\n', calFile);
    input('Place the car near the start wall (about 15 cm from the right wall) and press Enter... ', 's');
end
vCal = cal.v;  bCal = cal.b;
kScale = 1;  kSamples = [];      % online correction of the distance model
fprintf('Using v = %.2f cm/s, b = %.2f cm\n', vCal, bCal);

%% Map the room
runClock    = tic;
log         = [];
frontLog    = [];
legs        = struct('len', {}, 'type', {}, 'p0', {}, 'p1', {}, 'th', {});
pos         = [0; 0];
th          = 0;
failed      = false;
legEnd      = "";
driven      = 0;

mapFig = figure('Name', 'Room map (live)');
mapAx  = axes('Parent', mapFig);

for leg = 1:maxLegs
    fprintf('\n=== Leg %d ===\n', leg);
    driven        = 0;
    drivenAtFirst = NaN;
    Ffirst        = NaN;
    lastGood      = NaN;
    prevT         = NaN;
    nBadFront     = 0;
    legEnd        = "";

    while toc(runClock) < maxRunTime
        F = readFront(car, p);

        % ---- Reject suspicious readings using the model prediction
        predUsed = false;
        reanchor = false;
        if ~isnan(F) && ~isnan(lastGood) && ~isnan(prevT)
            pred = lastGood - segDist(prevT, vCal, bCal, kScale);
            if abs(F - pred) > frontGate
                F2 = readFront(car, p);
                if isnan(F2) || abs(F2 - F) > frontGate/2
                    F = max(pred, frontStopDist + frontTolerance + 1);
                    predUsed = true;
                    fprintf('Front reading disagrees with the prediction, using %.1f cm.\n', F);
                elseif F > pred
                    reanchor = true;
                    fprintf('Front distance jumped from about %.0f to %.0f cm: re-anchoring the leg length.\n', pred, F);
                end
            end
        end
        frontLog(end+1, :) = [toc(runClock), F]; %#ok<SAGROW>

        % ---- No front reading
        if isnan(F)
            if ~isnan(Ffirst)
                nBadFront = nBadFront + 1;
                fprintf('No usable front reading (%d of %d).\n', nBadFront, maxBadFront);
                if nBadFront >= maxBadFront
                    disp('Too many bad front readings in a row, stopping.');
                    failed = true; break;
                end
                continue;
            end
            if driven >= maxBlindDist
                disp('No front wall found within the blind distance limit.');
                failed = true; break;
            end
            fprintf('Front wall out of range, driving blind (%.0f cm so far).\n', driven);
            [rows, status, tMoved] = followWall(car, p, blindSegment, runClock);
            log = [log; rows]; %#ok<AGROW>
            driven = driven + segDist(tMoved, vCal, bCal, kScale);
            lastGood = NaN;  prevT = NaN;
            if status == "tooClose"
                failed = true; break;
            end
            continue;
        end

        % ---- Valid front reading
        nBadFront = 0;
        if isnan(Ffirst) || reanchor
            Ffirst = F;
            drivenAtFirst = driven;
        end

        % Keep the distance model tied to the real car
        if ~predUsed && ~reanchor && ~isnan(lastGood) && ~isnan(prevT) && prevT > 0.3
            meas  = lastGood - F;
            model = max(0, vCal * prevT + bCal);
            if model > 5
                ratio = meas / model;
                if ratio > 0.5 && ratio < 2
                    kSamples(end+1) = ratio; %#ok<SAGROW>
                    kScale = median(kSamples);
                end
            end
        end

        fprintf('Front wall at %.1f cm (distance model scale %.2f)\n', F, kScale);
        if F <= frontStopDist + frontTolerance && ~predUsed
            legEnd = "front";
            break;
        end

        % ---- Drive until about half of the remaining distance is used up
        slack = F - frontStopDist;
        driveTime = min(maxSegment, max(minSegment, ...
                    timeFor(segmentFraction * slack, vCal, bCal, kScale)));
        fprintf('  following the right wall for %.2f s\n', driveTime);

        lastGood = F;
        [rows, status, tMoved] = followWall(car, p, driveTime, runClock);
        log = [log; rows]; %#ok<AGROW>
        driven = driven + segDist(tMoved, vCal, bCal, kScale);
        prevT = tMoved;
        if status == "tooClose"
            failed = true; break;
        end
    end

    car.stop();
    if failed || legEnd == ""
        if ~failed, disp('Ran out of time.'); end
        break;
    end

    % ---- Leg length, pose update, left turn
    L = drivenAtFirst + (Ffirst - frontStopDist);
    legs(leg).len = L;  legs(leg).type = legEnd;
    fprintf('Leg %d: %.0f cm\n', leg, L);

    tHat = [cos(th); sin(th)];
    legs(leg).p0 = pos;  legs(leg).th = th;
    pos  = pos + L * tHat;
    legs(leg).p1 = pos;
    drawMap(mapAx, legs, targetDist, frontStopDist);

    pause(0.5);
    disp('Front wall: turning counterclockwise...');
    if ~turnLeft(car, tc), failed = true; break; end
    th = th + pi/2;
    car.pan(rightPanAngle);
    pause(servoSettle);
end

car.stop();

% A leg that was still in progress when the run ended is kept as a partial leg
if legEnd == "" && driven > 0
    k = numel(legs) + 1;
    tHat = [cos(th); sin(th)];
    legs(k).len = driven;  legs(k).type = "partial";
    legs(k).p0 = pos;  legs(k).p1 = pos + driven * tHat;  legs(k).th = th;
end

%% Results
nDone = numel(legs);
fprintf('\n===== Results =====\n');
for i = 1:nDone
    wl = wallLenOf(legs, i, targetDist, frontStopDist);
    if isnan(wl)
        fprintf('Leg %d (%s): path %.0f cm\n', i, legs(i).type, legs(i).len);
    else
        fprintf('Leg %d (%s): path %.0f cm, wall about %.0f cm\n', i, legs(i).type, legs(i).len, wl);
    end
end
if nDone >= 1
    fprintf('Leg 1 started mid-wall, so its length is only the part that was driven.\n');
end

if nDone == 4 && all([legs.type] == "front")
    offs = frontStopDist + targetDist;
    dimA = legs(3).len + offs;
    dimB = mean([legs(2).len, legs(4).len]) + offs;
    fprintf('\nRoom is about %.0f x %.0f cm, perimeter %.0f cm\n', dimA, dimB, 2*(dimA + dimB));
    fprintf('Leg 2 vs 4 disagree by %.1f cm (check of turn and sensor accuracy)\n', ...
            abs(legs(2).len - legs(4).len));
elseif failed
    disp('Run ended early, so no room dimensions were computed.');
else
    disp('Not a complete 4-leg rectangle, so only the leg lengths and the plot are reported.');
end
fprintf('Final distance model scale correction: %.2f\n', kScale);

%% Plots
if ~isempty(legs)
    drawMap(mapAx, legs, targetDist, frontStopDist);
    save('roomResult.mat', 'legs', 'targetDist', 'frontStopDist');
    figure('Name', 'Measured room');
    plotRoom(legs, targetDist, frontStopDist, gca);
end

if ~isempty(log)
    figure;
    subplot(2,1,1);
    plot(log(:,1), log(:,2), 'b-'); hold on;
    yline(targetDist, 'r--');
    ylabel('Distance to right wall (cm)'); legend('measured', 'target'); grid on;
    subplot(2,1,2);
    plot(log(:,1), log(:,3), 'k-');
    ylabel('Steer command'); xlabel('Time (s)'); grid on;
end

if ~isempty(frontLog)
    figure;
    plot(frontLog(:,1), frontLog(:,2), 'o-'); hold on;
    yline(frontStopDist, 'r--');
    ylabel('Front wall distance (cm)'); xlabel('Time (s)'); grid on;
    legend('front checks', 'stop distance');
end

%% Map helpers
function wl = wallLenOf(legs, i, targetDist, frontStopDist)
    % Wall length along leg i (cm), known only between two inside corners
    wl = NaN;
    if i > 1 && legs(i).type == "front" && legs(i-1).type == "front"
        wl = legs(i).len + frontStopDist + targetDist;
    end
end

function drawMap(ax, legs, targetDist, frontStopDist)
    % Car path (blue), right wall (red) and a label per leg
    cla(ax); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on');
    n = numel(legs);
    for i = 1:n
        p0 = legs(i).p0;  p1 = legs(i).p1;  th = legs(i).th;
        t  = [cos(th); sin(th)];
        nr = [sin(th); -cos(th)];

        if legs(i).type == "partial"
            plot(ax, [p0(1) p1(1)], [p0(2) p1(2)], 'm--', 'LineWidth', 1.5);
        else
            plot(ax, [p0(1) p1(1)], [p0(2) p1(2)], 'b-', 'LineWidth', 1.5);
        end
        plot(ax, p1(1), p1(2), 'bo');

        w0 = p0 + targetDist * nr;
        w1 = p1 + targetDist * nr;
        solid = false;
        if legs(i).type == "front"
            w1 = w1 + frontStopDist * t;
        end
        if i > 1 && legs(i-1).type == "front"
            w0 = w0 - targetDist * t;
            solid = legs(i).type == "front";
        end
        if solid
            plot(ax, [w0(1) w1(1)], [w0(2) w1(2)], 'r-', 'LineWidth', 2);
        else
            plot(ax, [w0(1) w1(1)], [w0(2) w1(2)], 'r:', 'LineWidth', 1.5);
        end

        mid = (p0 + p1) / 2 - 12 * nr;
        wl = wallLenOf(legs, i, targetDist, frontStopDist);
        if isnan(wl)
            lbl = sprintf('L%d: %.0f cm', i, legs(i).len);
        else
            lbl = sprintf('L%d: %.0f cm (wall %.0f)', i, legs(i).len, wl);
        end
        if legs(i).type == "partial", lbl = [lbl ' (partial)']; end
        text(ax, mid(1), mid(2), lbl, 'HorizontalAlignment', 'center', 'FontSize', 9);
    end
    if n >= 1
        plot(ax, legs(1).p0(1), legs(1).p0(2), 'g*', 'MarkerSize', 10);
    end
    xlabel(ax, 'x (cm)'); ylabel(ax, 'y (cm)');
    title(ax, sprintf('Dead-reckoned room map: %d leg(s)   blue = car path, red = wall, green star = start', n));
    drawnow;
end

%% Distance model helpers
function d = segDist(T, v, b, k)
    d = k * max(0, v * T + b);
end

function T = timeFor(dist, v, b, k)
    T = (dist / k - b) / v;
end

%% Calibration
function [cal, ok] = calibrateSpeed(car, p, vNominal, durs)
    % Drive segments toward a wall and fit  distance = v*T + b
    cal.v = vNominal;  cal.b = 0;  ok = false;
    clk = tic;

    F = readFront(car, p);
    if isnan(F) || F < 90
        disp('The calibration needs the car facing a wall at least 90 cm away (and within sensor range).');
        return;
    end

    T = [];  D = [];
    for i = 1:numel(durs)
        Tn = durs(i);
        if F - 1.3 * vNominal * Tn < 35
            continue;
        end
        [~, status, tDrive] = followWall(car, p, Tn, clk);
        if status == "tooClose"
            disp('Too close to the right wall during calibration. Move the car away from the side wall.');
            break;
        end
        Fn = readFront(car, p);
        if isnan(Fn)
            disp('Lost the front reading during calibration.');
            break;
        end
        T(end+1) = tDrive;  D(end+1) = F - Fn; %#ok<AGROW>
        fprintf('  drove %.2f s -> front distance dropped %.1f cm\n', tDrive, F - Fn);
        F = Fn;
    end
    car.stop();

    if numel(T) < 4
        disp('Too few valid calibration segments (need 4). Use a wall that is farther away.');
        return;
    end

    keep = true(size(T));
    for it = 1:3
        c = polyfit(T(keep), D(keep), 1);
        res = D - polyval(c, T);
        s = 1.4826 * median(abs(res(keep)));
        newKeep = abs(res) <= max(3, 3*s);
        if isequal(newKeep, keep) || nnz(newKeep) < 4, break; end
        keep = newKeep;
    end
    c = polyfit(T(keep), D(keep), 1);
    res = D(keep) - polyval(c, T(keep));
    fprintf('  fit: distance = %.2f * T %+.2f cm  (%d of %d points used, rms error %.2f cm)\n', ...
            c(1), c(2), nnz(keep), numel(T), sqrt(mean(res.^2)));

    figure;
    plot(T, D, 'ko'); hold on;
    plot(T(~keep), D(~keep), 'rx', 'MarkerSize', 10);
    tt = linspace(0, max(T), 20);
    plot(tt, polyval(c, tt), 'b-');
    xlabel('drive time (s)'); ylabel('distance moved (cm)'); grid on;
    title('Distance calibration');

    if c(1) < 0.2*vNominal || c(1) > 4*vNominal
        fprintf('Fitted speed %.1f cm/s is implausible, discarding the fit.\n', c(1));
        return;
    end
    cal.v = c(1);  cal.b = c(2);  ok = true;
end

%% Driving helpers
function [logRows, status, tDrive] = followWall(car, p, duration, runClock)
    % Right-wall P controller. With no right wall in range, it drives straight.
    %   status = "ok" | "tooClose"
    logRows = [];
    status = "ok";

    car.pan(p.rightPanAngle);
    pause(p.servoSettle);

    t0 = tic;
    while toc(t0) < duration
        s = nan(1, p.samplesPerRead);
        for k = 1:p.samplesPerRead
            s(k) = getDistance(car);
        end
        d = median(s, 'omitnan');

        if isnan(d) || d <= 0 || d > p.maxValidDist
            steer = 0;
        elseif d < p.minSafeDist
            disp('Too close to the right wall, stopping.');
            status = "tooClose";
            break;
        else
            err   = max(-p.maxErr, min(p.maxErr, d - p.targetDist));
            steer = max(-p.maxSteer, min(p.maxSteer, p.Kp * err));
        end

        % Too far from the wall (err > 0): right wheel faster
        rightSpeed = round(max(-255, min(255, p.baseSpeed + steer)));
        leftSpeed  = round(max(-255, min(255, p.baseSpeed - steer)));
        car.drive(leftSpeed, rightSpeed);

        logRows(end+1, :) = [toc(runClock), d, steer]; %#ok<AGROW>
        pause(p.loopDt);
        car.readDistance();
    end
    tDrive = toc(t0);
    car.stop();
end

function F = readFront(car, p)
    car.stop();
    car.pan(p.forwardPanAngle);
    pause(p.servoSettle);
    s = nan(1, p.frontSamples);
    for k = 1:p.frontSamples
        s(k) = getDistance(car);
    end
    s(s <= 0 | s > p.frontMaxValid) = NaN;
    F = median(s, 'omitnan');
end

function ok = turnLeft(car, tc)
    % Spin counterclockwise in place using the gyro
    ok = false;

    startAngle = 0;
    bias = 0;
    v = NaN;
    if tc.imuMode == "rate"
        s = nan(1, tc.biasSamples);
        for k = 1:tc.biasSamples
            s(k) = getImuValue(car, tc);
            pause(0.02);
        end
        bias = mean(s, 'omitnan');
        if isnan(bias)
            imuFieldError(car, tc);
        end
    else
        startAngle = getImuValue(car, tc);
        if isnan(startAngle)
            imuFieldError(car, tc);
        end
    end

    angle = 0;
    tLast = tic;
    t0 = tic;
    while toc(t0) < tc.timeout
        car.drive(-tc.wheelSign * tc.speed, tc.wheelSign * tc.speed);

        v = getImuValue(car, tc);
        dt = toc(tLast);
        tLast = tic;

        if ~isnan(v)
            if tc.imuMode == "rate"
                angle = angle + (v - bias) * tc.gyroScale * dt;
            else
                angle = mod(v - startAngle + 180, 360) - 180;
            end
        end

        if abs(angle) >= tc.angle - tc.margin
            ok = true;
            break;
        end
    end
    car.stop();

    fprintf('Turned about %.1f degrees.\n', abs(angle));
    if abs(angle) > 2 * tc.angle
        fprintf(['The gyro scale looks wrong: the integrated angle is far above the target.\n' ...
                 'Last raw gyro value %.1f, bias %.1f. Set gyroScale = 90 / (value from the hand rotation test).\n'], v, bias);
    end
    if ~ok
        disp('Turn timed out. Check imuField, imuMode and gyroScale, and which way the car spun.');
    end
end

function v = getImuValue(car, tc)
    v = NaN;
    r = car.readIMU();
    [names, vals] = flattenImu(r, "");
    for c = 1:numel(tc.imuField)
        want = lower(string(tc.imuField(c)));
        for i = 1:numel(names)
            nm = lower(names(i));
            parts = split(nm, ".");
            if nm == want || parts(end) == want
                v = vals(i);
                return
            end
        end
    end
end

function [names, vals] = flattenImu(r, prefix)
    names = strings(0, 1);
    vals = zeros(0, 1);
    if isstruct(r)
        r = r(1);
        f = fieldnames(r);
        for i = 1:numel(f)
            if prefix == ""
                nm = string(f{i});
            else
                nm = prefix + "." + string(f{i});
            end
            [n2, v2] = flattenImu(r.(f{i}), nm);
            names = [names; n2]; %#ok<AGROW>
            vals = [vals; v2]; %#ok<AGROW>
        end
    elseif isnumeric(r) && ~isempty(r)
        if isscalar(r)
            names = string(prefix);
            vals = double(r);
        else
            for i = 1:numel(r)
                names(end+1, 1) = prefix + "(" + i + ")"; %#ok<AGROW>
                vals(end+1, 1) = double(r(i)); %#ok<AGROW>
            end
        end
    end
end

function imuFieldError(car, tc)
    r = car.readIMU();
    [names, vals] = flattenImu(r, "");
    fprintf('Could not find an IMU field matching: %s\n', strjoin(string(tc.imuField), ', '));
    if isempty(names)
        disp('readIMU returned no numeric values. Raw response:');
        disp(r);
    else
        disp('Numeric values returned by readIMU:');
        for i = 1:numel(names)
            fprintf('  %s = %g\n', names(i), vals(i));
        end
    end
    error('Set imuField to the name above that is the rotation rate about the vertical axis.');
end

function d = getDistance(car)
    r = car.readDistance();
    d = NaN;
    if isnumeric(r) && isscalar(r)
        d = double(r);
    elseif isstruct(r)
        names = fieldnames(r);
        preferred = ["distance", "dist", "d", "d1", "cm"];
        for i = 1:numel(names)
            if any(lower(string(names{i})) == preferred) && isnumeric(r.(names{i}))
                d = double(r.(names{i})(1));
                return
            end
        end
        for i = 1:numel(names)
            if ~strcmpi(names{i}, 'N') && isnumeric(r.(names{i})) && ~isempty(r.(names{i}))
                d = double(r.(names{i})(1));
                return
            end
        end
    end
end

function safeStop(car)
    try
        car.stop();
    catch
    end
end

%% Room plot
function plotRoom(legs, targetDist, frontStopDist, ax)
% plotRoom()                       loads roomResult.mat (saved by the run)
% plotRoom([105 330 105 330])      leg lengths only (all legs end at a front wall)
%
% Solid red = wall with both ends known, dotted = one end unknown,
% dashed = assumed (3 corners measured), blue = car path, magenta = unfinished leg.

if nargin < 2 || isempty(targetDist),    targetDist = 15;    end
if nargin < 3 || isempty(frontStopDist), frontStopDist = 15; end
if nargin < 1 || isempty(legs)
    S = load('roomResult.mat');
    legs = S.legs;  targetDist = S.targetDist;  frontStopDist = S.frontStopDist;
end
if nargin < 4 || isempty(ax)
    figure('Name', 'Measured room');
    ax = axes;
end

if isnumeric(legs)
    L = legs(:)';
    s = struct('len', {}, 'type', {}, 'p0', {}, 'p1', {}, 'th', {});
    pos = [0; 0];
    for i = 1:numel(L)
        th = (i - 1) * pi/2;
        p1 = pos + L(i) * [cos(th); sin(th)];
        s(i).len = L(i);  s(i).type = "front";
        s(i).p0 = pos;    s(i).p1 = p1;   s(i).th = th;
        pos = p1;
    end
    legs = s;
end

n = numel(legs);
if n == 0
    cla(ax);  title(ax, 'No legs measured yet');
    return;
end
types   = string({legs.type});
isFront = types == "front";

corners = nan(2, n);
for i = 1:n
    if isFront(i)
        th = legs(i).th;
        t  = [cos(th); sin(th)];
        nr = [sin(th); -cos(th)];
        corners(:, i) = legs(i).p1 + targetDist * nr + frontStopDist * t;
    end
end

closed  = (n == 4) && all(isFront);
assumed = (n == 3) && all(isFront);
poly = [];  c4 = [];
if closed
    poly = corners;
elseif assumed
    c4 = corners(:,1) + corners(:,3) - corners(:,2);
    poly = [corners, c4];
end

cla(ax);  hold(ax, 'on');  grid(ax, 'on');
if ~isempty(poly)
    fill(ax, poly(1,:), poly(2,:), [0.80 0.90 1.00], 'FaceAlpha', 0.5, 'EdgeColor', 'none');
end

for i = 1:n
    th = legs(i).th;
    t  = [cos(th); sin(th)];
    nr = [sin(th); -cos(th)];

    if isFront(i)
        w1 = corners(:, i);
    else
        w1 = legs(i).p1 + targetDist * nr;
    end

    prevC = [];
    if i > 1 && isFront(i-1)
        prevC = corners(:, i-1);
    elseif i == 1 && closed
        prevC = corners(:, n);
    end
    if ~isempty(prevC)
        w0 = prevC;
        solid = isFront(i);
    else
        w0 = legs(i).p0 + targetDist * nr;
        solid = false;
    end

    len = norm(w1 - w0);
    mid = (w0 + w1) / 2 + 14 * nr;
    if solid
        plot(ax, [w0(1) w1(1)], [w0(2) w1(2)], 'r-', 'LineWidth', 2.5);
        lbl = sprintf('%.0f cm', len);
    else
        plot(ax, [w0(1) w1(1)], [w0(2) w1(2)], 'r:', 'LineWidth', 1.8);
        lbl = sprintf('>= %.0f cm', len);
    end
    text(ax, mid(1), mid(2), lbl, 'Color', [0.7 0 0], 'FontWeight', 'bold', ...
         'HorizontalAlignment', 'center');
end

if assumed
    ctr = mean(poly, 2);
    edges = {corners(:,3), c4, norm(corners(:,1) - corners(:,2)); ...
             c4, corners(:,1), norm(corners(:,3) - corners(:,2))};
    for k = 1:2
        a = edges{k,1};  b = edges{k,2};
        plot(ax, [a(1) b(1)], [a(2) b(2)], 'r--', 'LineWidth', 1.8);
        mid = (a + b) / 2;
        out = (mid - ctr) / max(norm(mid - ctr), eps);
        mid = mid + 14 * out;
        text(ax, mid(1), mid(2), sprintf('%.0f cm (assumed)', edges{k,3}), ...
             'Color', [0.7 0 0], 'HorizontalAlignment', 'center');
    end
end

cf = corners(:, isFront);
if ~isempty(cf)
    plot(ax, cf(1,:), cf(2,:), 'rs', 'MarkerFaceColor', 'r', 'MarkerSize', 7);
end
for i = 1:n
    p0 = legs(i).p0;  p1 = legs(i).p1;
    if types(i) == "partial"
        plot(ax, [p0(1) p1(1)], [p0(2) p1(2)], 'm--', 'LineWidth', 1.5);
    else
        plot(ax, [p0(1) p1(1)], [p0(2) p1(2)], 'b-', 'LineWidth', 1.2);
    end
end
plot(ax, legs(1).p0(1), legs(1).p0(2), 'g*', 'MarkerSize', 12, 'LineWidth', 1.5);

pts = [legs.p0, legs.p1, corners(:, isFront), c4];
mn = min(pts, [], 2) - 45;
mx = max(pts, [], 2) + 45;
xlim(ax, [mn(1) mx(1)]);  ylim(ax, [mn(2) mx(2)]);
axis(ax, 'equal');
xlabel(ax, 'x (cm)');  ylabel(ax, 'y (cm)');

h1 = plot(ax, NaN, NaN, 'r-',  'LineWidth', 2.5);
h2 = plot(ax, NaN, NaN, 'b-');
h3 = plot(ax, NaN, NaN, 'g*');
legend(ax, [h1 h2 h3], {'wall', 'car path (sensor)', 'start'}, 'Location', 'bestoutside');

if ~isempty(poly)
    W = max(poly(1,:)) - min(poly(1,:));
    H = max(poly(2,:)) - min(poly(2,:));
    if assumed
        note = ' (3 corners measured, 4th assumed)';
    else
        note = '';
    end
    title(ax, sprintf('Measured room: about %.0f x %.0f cm%s', W, H, note));
else
    title(ax, sprintf('Measured so far: %d leg(s), room outline needs 3 inside corners', n));
end
drawnow;
end