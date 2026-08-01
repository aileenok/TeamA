% run_step12_extract_simulink_feedback.m
% Simulink 실제 Ego 상태를 추출하고 Global → Frenet으로 변환한다.

clear;
clc;
close all;

project_startup;
prepare_simulink_session;

%% 1. Track 불러오기
trackFile = fullfile( ...
    "data", ...
    "processed_tracks", ...
    "Monza_processed.mat");

if ~isfile(trackFile)
    error("Processed track 파일이 없습니다: %s", trackFile);
end

trackData = load(trackFile, "track");
track = trackData.track;

%% 2. Simulink 모델 실행
modelName = "race_simulation";

load_system(modelName);

simIn = Simulink.SimulationInput(modelName);

simIn = simIn.setModelParameter( ...
    "StopTime", ...
    num2str(egoReferenceStopTime));

simOut = sim(simIn);

%% 3. 필요한 로그 존재 확인
requiredLogs = [
    "xEgoLog"
    "yEgoLog"
    "yawEgoRadLog"
    "vEgoLog"
    "vRefLog"
];

% SimulationOutput 안에 저장된 로그 이름 확인
availableLogs = string(who(simOut));

missingLogs = setdiff(requiredLogs, availableLogs);

if ~isempty(missingLogs)
    error( ...
        "SimulationOutput에 필요한 로그가 없습니다: %s\n" + ...
        "Ego Logging subsystem의 To Workspace 블록을 확인하세요.", ...
        strjoin(missingLogs, ", "));
end

fprintf("\nSimulationOutput logs found:\n");
disp(requiredLogs);

%% 4. Timeseries 추출
xEgoTS = get(simOut, "xEgoLog");
yEgoTS = get(simOut, "yEgoLog");
yawEgoTS = get(simOut, "yawEgoRadLog");
vEgoTS = get(simOut, "vEgoLog");
vRefTS = get(simOut, "vRefLog");

%% 5. 공통 길이로 정리
numSamples = min([
    numel(xEgoTS.Data)
    numel(yEgoTS.Data)
    numel(yawEgoTS.Data)
    numel(vEgoTS.Data)
]);

time = xEgoTS.Time(1:numSamples);

xEgo = xEgoTS.Data(1:numSamples);
yEgo = yEgoTS.Data(1:numSamples);
yawEgo = yawEgoTS.Data(1:numSamples);
vEgo = vEgoTS.Data(1:numSamples);

xEgo = xEgo(:);
yEgo = yEgo(:);
yawEgo = yawEgo(:);
vEgo = vEgo(:);
time = time(:);

%% 6. 유효 샘플 확인
validSamples = ...
    isfinite(xEgo) & ...
    isfinite(yEgo) & ...
    isfinite(yawEgo) & ...
    isfinite(vEgo);

if ~all(validSamples)
    error("Simulink Ego 상태에 NaN 또는 Inf가 포함되어 있습니다.");
end

%% 7. 전체 simulation state를 Frenet으로 변환
sEgo = zeros(numSamples, 1);
dEgo = zeros(numSamples, 1);
trackYaw = zeros(numSamples, 1);
headingRelativeToTrack = zeros(numSamples, 1);

for k = 1:numSamples

    frenetState = globalPoseToFrenetCustom( ...
        track, ...
        xEgo(k), ...
        yEgo(k), ...
        yawEgo(k));

    sEgo(k) = frenetState.s;
    dEgo(k) = frenetState.d;
    trackYaw(k) = frenetState.trackYaw;
    headingRelativeToTrack(k) = ...
        frenetState.headingRelativeToTrack;
end

%% 8. 초기·최종 상태 구성
egoInitial.x = xEgo(1);
egoInitial.y = yEgo(1);
egoInitial.yaw = yawEgo(1);
egoInitial.v = vEgo(1);
egoInitial.s = sEgo(1);
egoInitial.d = dEgo(1);

egoFinal.x = xEgo(end);
egoFinal.y = yEgo(end);
egoFinal.yaw = yawEgo(end);
egoFinal.v = vEgo(end);
egoFinal.s = sEgo(end);
egoFinal.d = dEgo(end);

egoFinal.trackYaw = trackYaw(end);
egoFinal.headingRelativeToTrack = ...
    headingRelativeToTrack(end);

%% 9. Track progress 계산
progress = mod( ...
    egoFinal.s - egoInitial.s, ...
    track.length);

vRefFinal = vRefTS.Data(end);
speedErrorFinal = vRefFinal - egoFinal.v;

%% 10. Planner 입력용 구조체
egoFeedback.time = time(end);

egoFeedback.x = egoFinal.x;
egoFeedback.y = egoFinal.y;
egoFeedback.yaw = egoFinal.yaw;
egoFeedback.v = egoFinal.v;

egoFeedback.s = egoFinal.s;
egoFeedback.d = egoFinal.d;

egoFeedback.trackYaw = egoFinal.trackYaw;
egoFeedback.headingRelativeToTrack = ...
    egoFinal.headingRelativeToTrack;

%% 11. 결과 출력
fprintf("\n=== Simulink Ego Feedback Extracted ===\n");

fprintf("\nInitial global state:\n");
fprintf("  x   : %.3f m\n", egoInitial.x);
fprintf("  y   : %.3f m\n", egoInitial.y);
fprintf("  yaw : %.6f rad\n", egoInitial.yaw);
fprintf("  v   : %.3f m/s\n", egoInitial.v);

fprintf("\nInitial Frenet state:\n");
fprintf("  s   : %.3f m\n", egoInitial.s);
fprintf("  d   : %.4f m\n", egoInitial.d);

fprintf("\nFinal global state:\n");
fprintf("  x   : %.3f m\n", egoFinal.x);
fprintf("  y   : %.3f m\n", egoFinal.y);
fprintf("  yaw : %.6f rad\n", egoFinal.yaw);
fprintf("  v   : %.3f m/s\n", egoFinal.v);

fprintf("\nFinal Frenet state:\n");
fprintf("  s               : %.3f m\n", egoFinal.s);
fprintf("  d               : %.4f m\n", egoFinal.d);
fprintf( ...
    "  heading/track   : %.6f rad (%.3f deg)\n", ...
    egoFinal.headingRelativeToTrack, ...
    rad2deg(egoFinal.headingRelativeToTrack));

fprintf("\nSimulation progress:\n");
fprintf("  Track progress   : %.3f m\n", progress);
fprintf("  Final speed error: %.3f m/s\n", speedErrorFinal);

%% 12. Frenet state 시각화
figure("Name", "Simulink Ego Frenet Feedback");

subplot(3,1,1);
plot(time, sEgo, "LineWidth", 1.5);
grid on;
xlabel("Time [s]");
ylabel("s [m]");
title("Ego Track Progress");

subplot(3,1,2);
plot(time, dEgo, "LineWidth", 1.5);
grid on;
xlabel("Time [s]");
ylabel("d [m]");
title("Ego Lateral Offset");

subplot(3,1,3);
plot( ...
    time, ...
    rad2deg(headingRelativeToTrack), ...
    "LineWidth", ...
    1.5);

grid on;
xlabel("Time [s]");
ylabel("Heading relative to track [deg]");
title("Ego Heading Relative to Track");

%% 13. Global 경로 확인
figure("Name", "Simulink Ego Global Feedback");

plot(track.x, track.y, "--", "LineWidth", 1.0);
hold on;

plot(xEgo, yEgo, "LineWidth", 1.5);

scatter( ...
    egoInitial.x, ...
    egoInitial.y, ...
    50, ...
    "filled");

scatter( ...
    egoFinal.x, ...
    egoFinal.y, ...
    50, ...
    "filled");

grid on;
axis equal;

xlabel("Global X [m]");
ylabel("Global Y [m]");
title("Simulink Ego State on Monza Track");

legend( ...
    "Track centerline", ...
    "Simulink Ego", ...
    "Initial state", ...
    "Final state", ...
    "Location", ...
    "best");

hold off;

%% 14. 결과 저장
feedbackFolder = fullfile( ...
    "data", ...
    "simulink_feedback");

if ~isfolder(feedbackFolder)
    mkdir(feedbackFolder);
end

feedbackFile = fullfile( ...
    feedbackFolder, ...
    "Monza_ego_feedback_v1.mat");

save( ...
    feedbackFile, ...
    "egoFeedback", ...
    "egoInitial", ...
    "egoFinal", ...
    "time", ...
    "xEgo", ...
    "yEgo", ...
    "yawEgo", ...
    "vEgo", ...
    "sEgo", ...
    "dEgo", ...
    "trackYaw", ...
    "headingRelativeToTrack");

fprintf("\nSaved feedback file:\n%s\n", feedbackFile);