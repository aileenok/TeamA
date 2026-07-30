% run_step03_curvature.m
% Monza 트랙의 raw 곡률과 smoothing 곡률을 계산하고 저장하는 스크립트

clear;
clc;
close all;

project_startup;

%% 1. 트랙 파일 경로 설정
trackFile = fullfile( ...
    "data", ...
    "external", ...
    "tum_racetrack_database", ...
    "tracks", ...
    "Monza.csv");

if ~isfile(trackFile)
    error("Monza 트랙 CSV 파일을 찾을 수 없습니다: %s", trackFile);
end

%% 2. 트랙 로드 및 전처리
% 곡률 계산 전의 공통 원본 구조체를 trackBase로 보관한다.
trackBase = loadTrack(trackFile, "TUM");

trackBase = preprocessTrack(trackBase);
trackBase = computeTrackNormals(trackBase);
trackBase = computeTrackBoundaries(trackBase);

%% 3. Raw / smoothed curvature 계산
% rawWindow = 1:
% computeCurvature 내부의 추가 smoothing을 적용하지 않은 곡률
%
% smoothWindow = 25:
% closed-track movmean smoothing을 적용한 주행용 곡률

rawWindow = 1;
smoothWindow = 25;

trackRaw = computeCurvature(trackBase, rawWindow);
trackSmooth = computeCurvature(trackBase, smoothWindow);

%% 4. 최종 track 구조체 구성
% 기본적으로 주행에는 smooth curvature를 사용하므로
% trackSmooth를 최종 track의 기반으로 사용한다.
track = trackSmooth;

% Raw 곡률: 검증 및 비교용
track.curvatureRaw = trackRaw.curvature;
track.curvatureRawAbs = trackRaw.curvatureAbs;
track.curvatureRawRadius = trackRaw.curvatureRadius;

% Smoothed 곡률: 주행 및 velocity planning용
track.curvatureSmooth = trackSmooth.curvature;
track.curvatureSmoothAbs = trackSmooth.curvatureAbs;
track.curvatureSmoothRadius = trackSmooth.curvatureRadius;

% 기존 코드 호환용 대표 곡률 필드
track.curvature = track.curvatureSmooth;
track.curvatureAbs = track.curvatureSmoothAbs;
track.curvatureRadius = track.curvatureSmoothRadius;

% Velocity planning에는 방향 부호가 아니라 곡률 크기를 사용
track.curvatureForVelocity = track.curvatureSmoothAbs;

% 곡률 계산 정보 저장
track.curvatureMethod = trackSmooth.curvatureMethod;

track.curvatureRawSmoothingWindow = ...
    trackRaw.curvatureSmoothingWindow;

track.curvatureSmoothSmoothingWindow = ...
    trackSmooth.curvatureSmoothingWindow;

% 기존 필드 호환성 유지
track.curvatureSmoothingWindow = ...
    trackSmooth.curvatureSmoothingWindow;

%% 5. 저장 전 데이터 검증
numPoints = track.numPoints;

curvatureFields = {
    "curvatureRaw", ...
    "curvatureRawAbs", ...
    "curvatureRawRadius", ...
    "curvatureSmooth", ...
    "curvatureSmoothAbs", ...
    "curvatureSmoothRadius", ...
    "curvatureForVelocity"
    };

for i = 1:numel(curvatureFields)
    fieldName = curvatureFields{i};
    values = track.(fieldName);

    if numel(values) ~= numPoints
        error( ...
            "%s의 길이가 track.numPoints와 다릅니다.", ...
            fieldName);
    end

    if any(~isfinite(values))
        error( ...
            "%s에 NaN 또는 Inf가 포함되어 있습니다.", ...
            fieldName);
    end
end

if any(track.curvatureForVelocity < 0)
    error("curvatureForVelocity에 음수 값이 포함되어 있습니다.");
end

%% 6. 결과 시각화
plotTrack(track);

figure("Name", "Raw Curvature");
plot( ...
    track.s, ...
    track.curvatureRaw, ...
    "LineWidth", ...
    1.2);

grid on;
xlabel("Track progress s [m]");
ylabel("Raw curvature \kappa [1/m]");
title("Raw Curvature Profile: " + string(track.name));
yline(0, "k--");

figure("Name", "Smoothed Curvature");
plot( ...
    track.s, ...
    track.curvatureSmooth, ...
    "LineWidth", ...
    1.5);

grid on;
xlabel("Track progress s [m]");
ylabel("Smoothed curvature \kappa [1/m]");
title("Smoothed Curvature Profile: " + string(track.name));
yline(0, "k--");

figure("Name", "Raw vs Smoothed Curvature");
plot( ...
    track.s, ...
    track.curvatureRaw, ...
    "LineWidth", ...
    0.8);

hold on;

plot( ...
    track.s, ...
    track.curvatureSmooth, ...
    "LineWidth", ...
    1.5);

grid on;
xlabel("Track progress s [m]");
ylabel("Curvature \kappa [1/m]");
title("Raw vs Smoothed Curvature: " + string(track.name));
legend("Raw", "Smoothed");
yline(0, "k--");
hold off;

%% 7. Processed track 저장
processedFolder = fullfile( ...
    "data", ...
    "processed_tracks");

if ~isfolder(processedFolder)
    mkdir(processedFolder);
end

saveFile = fullfile( ...
    processedFolder, ...
    "Monza_processed.mat");

save(saveFile, "track");

%% 8. 저장 결과 출력
fprintf("\n=== Monza Curvature Processing Completed ===\n");
fprintf("Saved file: %s\n", saveFile);
fprintf("Track name: %s\n", track.name);
fprintf("Number of points: %d\n", track.numPoints);
fprintf("Track length: %.2f m\n", track.length);

fprintf("\nRaw curvature:\n");
fprintf( ...
    "  Smoothing window: %d\n", ...
    track.curvatureRawSmoothingWindow);

fprintf( ...
    "  Max abs curvature: %.5f [1/m]\n", ...
    max(track.curvatureRawAbs));

fprintf( ...
    "  Min radius: %.2f [m]\n", ...
    min(track.curvatureRawRadius));

fprintf("\nSmoothed curvature:\n");
fprintf( ...
    "  Smoothing window: %d\n", ...
    track.curvatureSmoothSmoothingWindow);

fprintf( ...
    "  Max abs curvature: %.5f [1/m]\n", ...
    max(track.curvatureSmoothAbs));

fprintf( ...
    "  Min radius: %.2f [m]\n", ...
    min(track.curvatureSmoothRadius));