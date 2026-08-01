% run_step10_prepare_simulink_input.m
% 작업 3: simulinkCmd를 Simulink From Workspace 입력으로 변환한다.
%
% 선행 조건:
%   1) run_step09_costbaseddecision.m 실행 완료
%   2) data/results/Monza_cost_decision_v2.mat 안에 simulinkCmd 저장 완료
%
% 생성 변수:
%   egoXRefTS, egoYRefTS, egoYawRefTS, egoVRefTS : From Workspace 입력
%   egoActionCode, egoTargetD, egoTargetV         : Constant/monitoring 입력
%
% 저장 파일:
%   data/simulink_inputs/Monza_ego_simulink_input_v1.mat

clearvars;
clc;
close all;

project_startup;

%% 1. 작업 2 결과 불러오기
resultFile = fullfile( ...
    "data", ...
    "results", ...
    "Monza_cost_decision_v2.mat");

if ~isfile(resultFile)
    error( ...
        "결과 파일을 찾을 수 없습니다.\n" + ...
        "먼저 run_step09_costbaseddecision.m을 실행하세요.\n" + ...
        "Expected file: %s", ...
        resultFile);
end

resultData = load(resultFile, "simulinkCmd");

if ~isfield(resultData, "simulinkCmd")
    error( ...
        "결과 파일에 simulinkCmd가 없습니다.\n" + ...
        "작업 2에서 run_step09_costbaseddecision.m의 save 목록에 " + ...
        "simulinkCmd를 추가했는지 확인하세요.");
end

simulinkCmd = resultData.simulinkCmd;

%% 2. 필수 필드 검사
requiredFields = [ ...
    "timeRef", ...
    "xRef", ...
    "yRef", ...
    "yawRef", ...
    "vRef", ...
    "actionCode", ...
    "targetD", ...
    "targetV" ...
    ];

for i = 1:numel(requiredFields)
    fieldName = requiredFields(i);

    if ~isfield(simulinkCmd, fieldName)
        error("simulinkCmd에 필수 필드 '%s'가 없습니다.", fieldName);
    end
end

%% 3. Reference를 column vector로 정리
timeRef = double(simulinkCmd.timeRef(:));
xRef = double(simulinkCmd.xRef(:));
yRef = double(simulinkCmd.yRef(:));
yawRef = double(simulinkCmd.yawRef(:));
vRef = double(simulinkCmd.vRef(:));

% Simulink 시뮬레이션 시간은 0초부터 시작하도록 맞춘다.
timeRef = timeRef - timeRef(1);

%% 3-1. Reference path curvature 계산
% yawRef는 unwrap된 연속 각도여야 한다.
% 경로상 누적 이동거리 sPath에 대한 yaw 변화율로 곡률을 구한다.

dxPath = diff(xRef);
dyPath = diff(yRef);

dsPath = hypot(dxPath, dyPath);

if any(dsPath <= 1e-6)
    error( ...
        "Reference 경로에 서로 지나치게 가까운 중복 점이 있습니다.");
end

sPath = [0; cumsum(dsPath)];

curvatureRef = gradient(yawRef, sPath);
curvatureRef = curvatureRef(:);

if any(~isfinite(curvatureRef))
    error("curvatureRef에 NaN 또는 Inf가 포함되어 있습니다.");
end

%% 4. 데이터 유효성 검사
numRefPoints = numel(timeRef);

if numRefPoints < 2
    error("Reference point가 2개 미만입니다.");
end

if any(~isfinite(timeRef)) || any(diff(timeRef) <= 0)
    error("timeRef는 유한하고 엄격히 증가해야 합니다.");
end

referenceNames = ["xRef", "yRef", "yawRef", "vRef"];
referenceValues = {xRef, yRef, yawRef, vRef};

for i = 1:numel(referenceValues)
    values = referenceValues{i};

    if numel(values) ~= numRefPoints
        error("%s 길이가 timeRef 길이와 다릅니다.", referenceNames(i));
    end

    if any(~isfinite(values))
        error("%s에 NaN 또는 Inf가 포함되어 있습니다.", referenceNames(i));
    end
end

%% 5. From Workspace용 timeseries 생성
egoXRefTS = timeseries(xRef, timeRef);
egoXRefTS.Name = 'egoXRef';

egoYRefTS = timeseries(yRef, timeRef);
egoYRefTS.Name = 'egoYRef';

egoYawRefTS = timeseries(yawRef, timeRef);
egoYawRefTS.Name = 'egoYawRef';

egoVRefTS = timeseries(vRef, timeRef);
egoVRefTS.Name = 'egoVRef';

% 선택 사항: 네 신호를 한 블록으로 불러오고 싶을 때 사용할 수 있다.
% 열 순서: [xRef, yRef, yawRef, vRef]
egoReferenceTS = timeseries( ...
    [xRef, yRef, yawRef, vRef], ...
    timeRef);
egoReferenceTS.Name = 'egoReference';

egoCurvatureRefTS = timeseries( ...
    curvatureRef, ...
    timeRef, ...
    "Name", ...
    "egoCurvatureRef");

%% 6. Supervisory scalar 준비
if isfield(simulinkCmd, "decisionValid")
    egoDecisionValid = logical(simulinkCmd.decisionValid);
elseif isfield(simulinkCmd, "valid")
    egoDecisionValid = logical(simulinkCmd.valid);
else
    egoDecisionValid = true;
end

egoActionCode = uint8(simulinkCmd.actionCode);
egoTargetD = double(simulinkCmd.targetD);
egoTargetV = double(simulinkCmd.targetV);

egoReferenceNumPoints = uint16(numRefPoints);
egoReferenceStopTime = double(timeRef(end));

if isfield(simulinkCmd, "sampleTime")
    egoReferenceSampleTime = double(simulinkCmd.sampleTime);
else
    egoReferenceSampleTime = double(timeRef(2) - timeRef(1));
end

%% 7. MAT 파일로 저장
outputFolder = fullfile("data", "simulink_inputs");

if ~isfolder(outputFolder)
    mkdir(outputFolder);
end

outputFile = fullfile( ...
    outputFolder, ...
    "Monza_ego_simulink_input_v2.mat");

save(outputFile, ...
    "simulinkCmd", ...
    "egoXRefTS", ...
    "egoYRefTS", ...
    "egoYawRefTS", ...
    "egoVRefTS", ...
    "egoReferenceTS", ...
    "egoDecisionValid", ...
    "egoActionCode", ...
    "egoTargetD", ...
    "egoTargetV", ...
    "egoReferenceSampleTime", ...
    "egoReferenceNumPoints", ...
    "egoReferenceStopTime", ...
    "egoCurvatureRefTS");

%% 8. Command Window 요약
fprintf("\n=== Simulink Input Data Prepared ===\n");
fprintf("Decision valid : %d\n", egoDecisionValid);
fprintf("Action code    : %d\n", egoActionCode);
fprintf("Target d       : %.3f m\n", egoTargetD);
fprintf("Target v       : %.3f m/s\n", egoTargetV);
fprintf("Reference size : %d points\n", egoReferenceNumPoints);
fprintf("Reference dt   : %.3f s\n", egoReferenceSampleTime);
fprintf("Stop time      : %.3f s\n", egoReferenceStopTime);
fprintf("Saved file     : %s\n", outputFile);

%% 9. 빠른 그래프 검증
% figure 1(x, y, yaw)
figure("Name", "Simulink Input Reference Check");
tiledlayout(3, 1);

nexttile;
plot(xRef, yRef, "LineWidth", 1.5);
axis equal;
grid on;
xlabel("xRef [m]");
ylabel("yRef [m]");
title("Global XY Reference");

nexttile;
plot(timeRef, yawRef, "LineWidth", 1.5);
grid on;
xlabel("Time [s]");
ylabel("yawRef [rad]");
title("Reference Yaw");

nexttile;
plot(timeRef, vRef, "LineWidth", 1.5);
grid on;
xlabel("Time [s]");
ylabel("vRef [m/s]");
title("Reference Speed");

% figure 2(curvature)
figure("Name", "Reference Curvature");
plot(timeRef, curvatureRef, "LineWidth", 1.5);
grid on;
xlabel("Time [s]");
ylabel("Curvature [rad/m]");
title("Reference Path Curvature");
