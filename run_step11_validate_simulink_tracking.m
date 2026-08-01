% run_step11_validate_simulink_tracking.m
% Ego Simulink 폐루프 경로 추종 결과 정량 검증

clear;
clc;
close all;

project_startup;
prepare_simulink_session;

%% 1. 모델 실행
modelName = "race_simulation";

load_system(modelName);

simOut = sim( ...
    modelName, ...
    "StopTime", ...
    num2str(egoReferenceStopTime));

%% 2. To Workspace 결과 추출
xRefTS = simOut.xRefLog;
yRefTS = simOut.yRefLog;

xEgoTS = simOut.xEgoLog;
yEgoTS = simOut.yEgoLog;

vRefTS = simOut.vRefLog;
vEgoTS = simOut.vEgoLog;

lateralErrorTS = simOut.lateralErrorLog;
headingErrorTS = simOut.headingErrorLog;

steerCmdDegTS = simOut.steerCmdDegLog;
yawRateEgoDegTS = simOut.yawRateEgoDegLog;

%% 3. 데이터 벡터 정리
t = lateralErrorTS.Time(:);

xRef = xRefTS.Data(:);
yRef = yRefTS.Data(:);

xEgo = xEgoTS.Data(:);
yEgo = yEgoTS.Data(:);

vRef = vRefTS.Data(:);
vEgo = vEgoTS.Data(:);

lateralError = lateralErrorTS.Data(:);
headingError = headingErrorTS.Data(:);

steerCmdDeg = steerCmdDegTS.Data(:);
yawRateEgoDeg = yawRateEgoDegTS.Data(:);

%% 4. 수치 유효성 검사
signalsToCheck = {
    xRef
    yRef
    xEgo
    yEgo
    vRef
    vEgo
    lateralError
    headingError
    steerCmdDeg
    yawRateEgoDeg
    };

signalNames = [
    "xRef"
    "yRef"
    "xEgo"
    "yEgo"
    "vRef"
    "vEgo"
    "lateralError"
    "headingError"
    "steerCmdDeg"
    "yawRateEgoDeg"
    ];

for i = 1:numel(signalsToCheck)
    if any(~isfinite(signalsToCheck{i}))
        error( ...
            "%s에 NaN 또는 Inf가 포함되어 있습니다.", ...
            signalNames(i));
    end
end

%% 5. 성능 지표 계산
speedError = vRef - vEgo;

lateralRMSE = sqrt(mean(lateralError.^2));
lateralMaxAbs = max(abs(lateralError));

headingRMSErad = sqrt(mean(headingError.^2));
headingMaxAbsRad = max(abs(headingError));

speedRMSE = sqrt(mean(speedError.^2));
speedMaxAbs = max(abs(speedError));

steerMaxAbsDeg = max(abs(steerCmdDeg));
yawRateMaxAbsDeg = max(abs(yawRateEgoDeg));

headingRMSEDeg = rad2deg(headingRMSErad);
headingMaxAbsDeg = rad2deg(headingMaxAbsRad);

%% 6. 결과 출력
fprintf("\n=== Ego Simulink Tracking Validation ===\n");

fprintf("\nLateral tracking:\n");
fprintf("  RMSE          : %.4f m\n", lateralRMSE);
fprintf("  Maximum error : %.4f m\n", lateralMaxAbs);

fprintf("\nHeading tracking:\n");
fprintf("  RMSE          : %.4f deg\n", headingRMSEDeg);
fprintf("  Maximum error : %.4f deg\n", headingMaxAbsDeg);

fprintf("\nSpeed tracking:\n");
fprintf("  RMSE          : %.4f m/s\n", speedRMSE);
fprintf("  Maximum error : %.4f m/s\n", speedMaxAbs);

fprintf("\nControl response:\n");
fprintf("  Maximum steering : %.4f deg\n", steerMaxAbsDeg);
fprintf("  Maximum yaw rate : %.4f deg/s\n", yawRateMaxAbsDeg);

%% 7. 초기 통과 기준
% 프로젝트 첫 통합시험용 기준이며 공식 차량 성능 규격은 아님.
passLateral = lateralMaxAbs < 0.20;
passHeading = headingMaxAbsDeg < 0.50;
passSpeed = speedMaxAbs < 2.00;
passSteering = steerMaxAbsDeg < 20.0;

allPassed = ...
    passLateral && ...
    passHeading && ...
    passSpeed && ...
    passSteering;

fprintf("\nValidation gates:\n");
fprintf("  Lateral error < 0.20 m : %d\n", passLateral);
fprintf("  Heading error < 0.50°  : %d\n", passHeading);
fprintf("  Speed error < 2.00 m/s : %d\n", passSpeed);
fprintf("  Steering not saturated : %d\n", passSteering);
fprintf("  Overall pass            : %d\n", allPassed);

%% 8. Reference / actual XY 비교
figure("Name", "Reference vs Actual XY");

plot( ...
    xRef, ...
    yRef, ...
    "--", ...
    "LineWidth", ...
    1.5);

hold on;

plot( ...
    xEgo, ...
    yEgo, ...
    "LineWidth", ...
    1.5);

grid on;
axis equal;

xlabel("Global X [m]");
ylabel("Global Y [m]");
title("Reference vs Actual Ego Path");
legend("Reference", "Actual", "Location", "best");

hold off;

%% 9. Tracking error
figure("Name", "Tracking Errors");

subplot(2,1,1);

plot(t, lateralError, "LineWidth", 1.5);
grid on;
xlabel("Time [s]");
ylabel("Lateral error [m]");
title("Lateral Tracking Error");

subplot(2,1,2);

plot(t, rad2deg(headingError), "LineWidth", 1.5);
grid on;
xlabel("Time [s]");
ylabel("Heading error [deg]");
title("Heading Tracking Error");

%% 10. 속도 비교
figure("Name", "Reference vs Actual Speed");

plot(vRefTS.Time, vRef, "--", "LineWidth", 1.5);
hold on;
plot(vEgoTS.Time, vEgo, "LineWidth", 1.5);

grid on;
xlabel("Time [s]");
ylabel("Speed [m/s]");
title("Reference vs Actual Speed");
legend("Reference", "Actual", "Location", "best");

hold off;

%% 11. 조향 명령
figure("Name", "Steering Command");

plot( ...
    steerCmdDegTS.Time, ...
    steerCmdDeg, ...
    "LineWidth", ...
    1.5);

grid on;
xlabel("Time [s]");
ylabel("Steer command [deg]");
title("Stanley Steering Command");

yline(20, "--");
yline(-20, "--");

%% 12. 결과 저장
resultFolder = fullfile( ...
    "data", ...
    "results");

if ~isfolder(resultFolder)
    mkdir(resultFolder);
end

summary = table( ...
    lateralRMSE, ...
    lateralMaxAbs, ...
    headingRMSEDeg, ...
    headingMaxAbsDeg, ...
    speedRMSE, ...
    speedMaxAbs, ...
    steerMaxAbsDeg, ...
    yawRateMaxAbsDeg, ...
    allPassed);

resultFile = fullfile( ...
    resultFolder, ...
    "Monza_simulink_tracking_validation_v1.mat");

save( ...
    resultFile, ...
    "summary", ...
    "xRefTS", ...
    "yRefTS", ...
    "xEgoTS", ...
    "yEgoTS", ...
    "vRefTS", ...
    "vEgoTS", ...
    "lateralErrorTS", ...
    "headingErrorTS", ...
    "steerCmdDegTS", ...
    "yawRateEgoDegTS");

fprintf("\nSaved validation result:\n%s\n", resultFile);