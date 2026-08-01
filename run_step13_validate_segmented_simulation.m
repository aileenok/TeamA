% run_step13_validate_segmented_simulation.m
% Operating Point를 사용한 Simulink 연속 구간 실행 검증
%
% 비교:
%   A. 0~3초를 한 번에 실행
%   B. 0~1초, 1~2초, 2~3초로 나누어 연속 실행
%
% 두 실행의 최종 차량 상태가 거의 동일해야 한다.

clear;
clc;
close all;

project_startup;
prepare_simulink_session;

%% 1. 기본 설정
modelName = "race_simulation";

segmentDuration = 1.0;   % [s]
numSegments = 3;

totalStopTime = segmentDuration * numSegments;

load_system(modelName);

fprintf("\n=== Segmented Simulation Validation ===\n");
fprintf("Segment duration : %.3f s\n", segmentDuration);
fprintf("Number of segments: %d\n", numSegments);
fprintf("Total simulation : %.3f s\n", totalStopTime);

%% 2. 비교 기준: 0~3초를 한 번에 실행
fullSimIn = Simulink.SimulationInput(modelName);

fullSimIn = setModelParameter( ...
    fullSimIn, ...
    "StartTime", ...
    "0", ...
    "StopTime", ...
    num2str(totalStopTime), ...
    "SaveFinalState", ...
    "on", ...
    "SaveOperatingPoint", ...
    "on", ...
    "FinalStateName", ...
    "xFinal");

fullSimOut = sim(fullSimIn);

fullFinalState = extractFinalEgoState(fullSimOut);

fprintf("\n--- Single 3-second simulation ---\n");
printEgoState(fullFinalState);

%% 3. Operating Point 기반 구간별 실행
segmentOutputs = cell(numSegments, 1);
segmentFinalStates = repmat( ...
    struct( ...
        "time", NaN, ...
        "x", NaN, ...
        "y", NaN, ...
        "yaw", NaN, ...
        "v", NaN), ...
    numSegments, ...
    1);

operatingPoint = [];

for segmentIndex = 1:numSegments

    segmentStopTime = segmentIndex * segmentDuration;

    simIn = Simulink.SimulationInput(modelName);

    simIn = setModelParameter( ...
        simIn, ...
        "StartTime", ...
        "0", ...
        "StopTime", ...
        num2str(segmentStopTime), ...
        "SaveFinalState", ...
        "on", ...
        "SaveOperatingPoint", ...
        "on", ...
        "FinalStateName", ...
        "xFinal");

    % 두 번째 구간부터 직전 구간의 Operating Point에서 재개
    if segmentIndex > 1
        simIn = setInitialState( ...
            simIn, ...
            operatingPoint);
    end

    fprintf( ...
        "\nRunning segment %d: %.3f → %.3f s\n", ...
        segmentIndex, ...
        (segmentIndex - 1) * segmentDuration, ...
        segmentStopTime);

    simOut = sim(simIn);

    %% Operating Point 저장
    availableOutputs = string(who(simOut));

    if ~ismember("xFinal", availableOutputs)
        error( ...
            "Segment %d 결과에 xFinal Operating Point가 없습니다.", ...
            segmentIndex);
    end

    operatingPoint = get(simOut, "xFinal");

    if ~isa(operatingPoint, "Simulink.op.ModelOperatingPoint")
        error( ...
            "xFinal이 ModelOperatingPoint 객체가 아닙니다. " + ...
            "실제 class: %s", ...
            class(operatingPoint));
    end

    segmentOutputs{segmentIndex} = simOut;

    segmentFinalStates(segmentIndex) = ...
        extractFinalEgoState(simOut);

    fprintf( ...
        "Operating Point snapshot time: %.6f s\n", ...
        operatingPoint.snapshotTime);

    printEgoState(segmentFinalStates(segmentIndex));
end

segmentedFinalState = segmentFinalStates(end);

%% 4. 최종 상태 차이 계산
deltaX = segmentedFinalState.x - fullFinalState.x;
deltaY = segmentedFinalState.y - fullFinalState.y;

deltaPosition = hypot(deltaX, deltaY);

deltaYaw = atan2( ...
    sin(segmentedFinalState.yaw - fullFinalState.yaw), ...
    cos(segmentedFinalState.yaw - fullFinalState.yaw));

deltaV = segmentedFinalState.v - fullFinalState.v;

fprintf("\n=== Final State Comparison ===\n");

fprintf("\nSingle-run final state:\n");
printEgoState(fullFinalState);

fprintf("\nSegmented final state:\n");
printEgoState(segmentedFinalState);

fprintf("\nDifference:\n");
fprintf("  delta X        : %+.12e m\n", deltaX);
fprintf("  delta Y        : %+.12e m\n", deltaY);
fprintf("  position norm  : %.12e m\n", deltaPosition);
fprintf("  delta yaw      : %+.12e rad\n", deltaYaw);
fprintf("  delta speed    : %+.12e m/s\n", deltaV);

%% 5. 연속 실행 검증 기준
% 구간 실행과 단일 실행의 수치적 동등성 검증 기준
% 차량 제어 성능 규격이 아니라 simulation consistency 기준이다.
positionTolerance = 1e-2;         % 1 cm
yawTolerance = deg2rad(1e-2);     % 0.01 deg
speedTolerance = 1e-3;            % 0.001 m/s

passPosition = deltaPosition < positionTolerance;
passYaw = abs(deltaYaw) < yawTolerance;
passSpeed = abs(deltaV) < speedTolerance;

overallPass = ...
    passPosition && ...
    passYaw && ...
    passSpeed;

fprintf("\nValidation gates:\n");
fprintf( ...
    "  Position difference < %.1e m   : %d\n", ...
    positionTolerance, ...
    passPosition);

fprintf( ...
    "  Yaw difference < %.1e rad      : %d\n", ...
    yawTolerance, ...
    passYaw);

fprintf( ...
    "  Speed difference < %.1e m/s    : %d\n", ...
    speedTolerance, ...
    passSpeed);

fprintf("  Overall pass                    : %d\n", overallPass);

if ~overallPass
    warning( ...
        "구간 실행 결과가 단일 실행과 허용 오차 내에서 일치하지 않습니다.");
end

%% 6. Segment별 최종 상태 시각화
segmentTime = [segmentFinalStates.time]';
segmentX = [segmentFinalStates.x]';
segmentY = [segmentFinalStates.y]';
segmentYaw = [segmentFinalStates.yaw]';
segmentV = [segmentFinalStates.v]';

figure("Name", "Segmented Simulation Final States");

subplot(3,1,1);

plot( ...
    segmentTime, ...
    segmentX, ...
    "o-", ...
    "LineWidth", ...
    1.5);

hold on;

plot( ...
    segmentTime, ...
    segmentY, ...
    "o-", ...
    "LineWidth", ...
    1.5);

grid on;
xlabel("Simulation time [s]");
ylabel("Position [m]");
title("Segment Final Global Position");
legend("x", "y", "Location", "best");

hold off;

subplot(3,1,2);

plot( ...
    segmentTime, ...
    segmentYaw, ...
    "o-", ...
    "LineWidth", ...
    1.5);

grid on;
xlabel("Simulation time [s]");
ylabel("Yaw [rad]");
title("Segment Final Yaw");

subplot(3,1,3);

plot( ...
    segmentTime, ...
    segmentV, ...
    "o-", ...
    "LineWidth", ...
    1.5);

grid on;
xlabel("Simulation time [s]");
ylabel("Speed [m/s]");
title("Segment Final Speed");

%% 7. 결과 저장
resultFolder = fullfile( ...
    "data", ...
    "results");

if ~isfolder(resultFolder)
    mkdir(resultFolder);
end

validationSummary = table( ...
    deltaPosition, ...
    deltaYaw, ...
    deltaV, ...
    passPosition, ...
    passYaw, ...
    passSpeed, ...
    overallPass);

resultFile = fullfile( ...
    resultFolder, ...
    "Monza_segmented_simulation_validation_v1.mat");

save( ...
    resultFile, ...
    "validationSummary", ...
    "fullFinalState", ...
    "segmentFinalStates", ...
    "segmentedFinalState", ...
    "operatingPoint", ...
    "segmentDuration", ...
    "numSegments");

fprintf("\nSaved validation result:\n%s\n", resultFile);


%% Local functions
function state = extractFinalEgoState(simOut)
% SimulationOutput의 마지막 Ego global state를 추출한다.

    requiredLogs = [
        "xEgoLog"
        "yEgoLog"
        "yawEgoRadLog"
        "vEgoLog"
    ];

    availableLogs = string(who(simOut));
    missingLogs = setdiff(requiredLogs, availableLogs);

    if ~isempty(missingLogs)
        error( ...
            "SimulationOutput에 필요한 로그가 없습니다: %s", ...
            strjoin(missingLogs, ", "));
    end

    xTS = get(simOut, "xEgoLog");
    yTS = get(simOut, "yEgoLog");
    yawTS = get(simOut, "yawEgoRadLog");
    vTS = get(simOut, "vEgoLog");

    state.time = double(xTS.Time(end));
    state.x = double(xTS.Data(end));
    state.y = double(yTS.Data(end));
    state.yaw = double(yawTS.Data(end));
    state.v = double(vTS.Data(end));

    values = [
        state.time
        state.x
        state.y
        state.yaw
        state.v
    ];

    if any(~isfinite(values))
        error("최종 Ego 상태에 NaN 또는 Inf가 포함되어 있습니다.");
    end
end


function printEgoState(state)
% Ego state를 동일한 형식으로 출력한다.

    fprintf("  time : %.6f s\n", state.time);
    fprintf("  x    : %.6f m\n", state.x);
    fprintf("  y    : %.6f m\n", state.y);
    fprintf("  yaw  : %.9f rad\n", state.yaw);
    fprintf("  v    : %.6f m/s\n", state.v);
end