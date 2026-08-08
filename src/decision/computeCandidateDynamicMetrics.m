function dynamic = computeCandidateDynamicMetrics(candidate, vehicle, track)
% computeCandidateDynamicMetrics
% Frenet candidate trajectory(s,d,v,time)를 바탕으로
% Simulink 연결 전 사용할 dynamic feasibility proxy를 계산한다.
%
% createCandidateTrajectory에서 실제 candidate x/y geometry를 기준으로
% 계산한 pathCurvature를 그대로 사용한다.
% Dynamic feasibility와 Stanley controller가 동일한 path curvature를
% 사용하도록 여기서는 curvature를 다시 계산하지 않는다.
%
% 이 방식은 piecewise-linear global interpolation 경계에서 발생하는
% 비정상적인 curvature spike를 줄인다.
%
% 계산 항목:
%   - candidate path curvature
%   - longitudinal acceleration
%   - lateral acceleration demand
%   - longitudinal/lateral utilization
%   - simplified friction utilization
%   - required steering angle
%   - yaw-rate demand
%
% actual tire slip angle은 현재 candidate에 vx, vy, actual yaw rate가 없으므로
% 계산하지 않는다. Simulink 3DOF 연결 후 활성화한다.

arguments
    candidate struct
    vehicle struct
    track struct
end

%% 1. 입력 정리
requiredCandidateFields = [ ...
    "time", ...
    "s", ...
    "d", ...
    "v", ...
    "pathCurvature"];

for fieldName = requiredCandidateFields
    if ~isfield(candidate, fieldName)
        error("candidate.%s 필드가 필요합니다.", fieldName);
    end
end

requiredTrackFields = ["s", "curvature", "length"];

for fieldName = requiredTrackFields
    if ~isfield(track, fieldName)
        error("track.%s 필드가 필요합니다.", fieldName);
    end
end

t = double(candidate.time(:));
sRaw = double(candidate.s(:));
d = double(candidate.d(:));
v = double(candidate.v(:));

pathCurvature = ...
    double(candidate.pathCurvature(:));

n = numel(t);

if n < 3
    error("Dynamic metric 계산에는 최소 3개 이상의 trajectory point가 필요합니다.");
end

if numel(sRaw) ~= n || ...
        numel(d) ~= n || ...
        numel(v) ~= n || ...
        numel(pathCurvature) ~= n

    error( ...
        "candidate.time, s, d, v, pathCurvature 길이가 서로 다릅니다.");
end

if any(~isfinite([t; sRaw; d; v; pathCurvature]))
    error("candidate trajectory에 NaN 또는 Inf가 포함되어 있습니다.");
end

if any(diff(t) <= 0)
    error("candidate.time은 strictly increasing이어야 합니다.");
end

trackLength = double(track.length);

if ~isscalar(trackLength) || ~isfinite(trackLength) || trackLength <= 0
    error("track.length는 유한한 양의 스칼라여야 합니다.");
end

%% 2. Candidate s를 lap 경계에서도 연속이 되도록 unwrap
s = unwrapTrackProgress(sRaw, trackLength);

ds = diff(s);

if any(ds <= 1.0e-6)
    error( ...
        "candidate.s는 전진 방향으로 증가해야 합니다. " + ...
        "최소 ds = %.6e m", ...
        min(ds));
end

%% 3. Candidate 위치의 reference-track curvature 보간
kappaReference = interpolatePeriodicTrackCurvature( ...
    track, ...
    s);

%% 4. 실제 candidate path curvature

% createCandidateTrajectory에서 실제 candidate x/y geometry를
% 기준으로 계산한 동일한 curvature를 사용한다.
% planner feasibility와 Stanley controller가 같은 path geometry를
% 평가하도록 여기서 다시 계산하지 않는다.

kappa = pathCurvature;

%% 5. Longitudinal acceleration
aX = gradient(v, t);

if n >= 5
    aX = smoothdata(aX, "movmean", 3);
end

%% 6. Lateral acceleration demand
aY = v.^2 .* abs(kappa);

aYLimit = vehicle.maxLateralAccel;

%% 7. Longitudinal utilization
aXUtil = zeros(size(aX));

accelIdx = aX >= 0;
brakeIdx = aX < 0;

aXUtil(accelIdx) = ...
    aX(accelIdx) / max(vehicle.maxAccel, eps);

aXUtil(brakeIdx) = ...
    -aX(brakeIdx) / max(vehicle.maxDecel, eps);

%% 8. Lateral utilization
aYUtil = aY / max(aYLimit, eps);

%% 9. Simplified friction utilization
% 실제 tire friction ellipse를 완전히 재현하는 모델이 아니라
% MATLAB candidate 단계의 feasibility proxy이다.
frictionUtil = sqrt(aXUtil.^2 + aYUtil.^2);

%% 10. Required steering angle
steerRequired = atan(vehicle.wheelbase .* kappa);
steerUtil = abs(steerRequired) / max(vehicle.maxSteer, eps);

%% 11. Yaw-rate demand
yawRateDemand = v .* kappa;

%% 12. Edge numerical noise를 줄이기 위한 평가 index
if n >= 7
    evalIdx = 3:(n-2);
else
    evalIdx = 1:n;
end

%% 13. 결과 저장
dynamic.curvature = kappa;
dynamic.referenceCurvature = kappaReference;

dynamic.aX = aX;
dynamic.aY = aY;

dynamic.aXUtil = aXUtil;
dynamic.aYUtil = aYUtil;
dynamic.frictionUtil = frictionUtil;

dynamic.steerRequired = steerRequired;
dynamic.steerUtil = steerUtil;

dynamic.yawRateDemand = yawRateDemand;
dynamic.slipAvailable = false;

dynamic.maxAbsAX = max(abs(aX(evalIdx)));
dynamic.maxAY = max(aY(evalIdx));
dynamic.maxAXUtil = max(aXUtil(evalIdx));
dynamic.maxAYUtil = max(aYUtil(evalIdx));
dynamic.maxFrictionUtil = max(frictionUtil(evalIdx));
dynamic.maxSteerUtil = max(steerUtil(evalIdx));
dynamic.maxAbsYawRateDemand = max(abs(yawRateDemand(evalIdx)));

% 디버깅용: reference curvature와 candidate curvature의 차이
dynamic.maxAbsReferenceCurvature = ...
    max(abs(kappaReference(evalIdx)));

dynamic.maxAbsCandidateCurvature = ...
    max(abs(kappa(evalIdx)));

dynamic.maxCurvatureDifference = ...
    max(abs(kappa(evalIdx) - kappaReference(evalIdx)));

end


function sUnwrapped = unwrapTrackProgress(sRaw, trackLength)
% lap 경계에서 0으로 돌아가는 s를 연속 증가 형태로 변환한다.

sUnwrapped = zeros(size(sRaw));
sUnwrapped(1) = sRaw(1);

for i = 2:numel(sRaw)
    deltaS = sRaw(i) - sRaw(i-1);

    if deltaS < -0.5 * trackLength
        deltaS = deltaS + trackLength;
    elseif deltaS > 0.5 * trackLength
        deltaS = deltaS - trackLength;
    end

    sUnwrapped(i) = sUnwrapped(i-1) + deltaS;
end

end


function kappaQuery = interpolatePeriodicTrackCurvature(track, sQuery)
% 닫힌 트랙의 곡률을 주기적으로 보간한다.

trackS = double(track.s(:));
trackKappa = double(track.curvature(:));
trackLength = double(track.length);

if numel(trackS) ~= numel(trackKappa)
    error("track.s와 track.curvature 길이가 서로 다릅니다.");
end

valid = isfinite(trackS) & isfinite(trackKappa);
trackS = trackS(valid);
trackKappa = trackKappa(valid);

if numel(trackS) < 3
    error("곡률 보간에는 최소 3개의 유효한 track point가 필요합니다.");
end

[trackS, sortIndex] = sort(trackS, "ascend");
trackKappa = trackKappa(sortIndex);

[trackS, uniqueIndex] = unique(trackS, "stable");
trackKappa = trackKappa(uniqueIndex);

trackStart = trackS(1);

% 첫 점과 마지막 점이 한 lap 차이로 같은 위치를 나타내면
% 주기 확장 전 마지막 중복 endpoint를 제거한다.
endpointTolerance = max(1.0e-6, 1.0e-8 * trackLength);

if numel(trackS) >= 3 && ...
        abs((trackS(end) - trackStart) - trackLength) ...
        <= endpointTolerance

    trackS(end) = [];
    trackKappa(end) = [];
end

sWrapped = mod( ...
    sQuery - trackStart, ...
    trackLength) ...
    + trackStart;

trackSExtended = [ ...
    trackS(end) - trackLength
    trackS
    trackS(1) + trackLength
    ];

trackKappaExtended = [ ...
    trackKappa(end)
    trackKappa
    trackKappa(1)
    ];

kappaQuery = interp1( ...
    trackSExtended, ...
    trackKappaExtended, ...
    sWrapped, ...
    "linear");

if any(~isfinite(kappaQuery))
    error("track curvature 보간 결과에 NaN 또는 Inf가 포함되어 있습니다.");
end

kappaQuery = kappaQuery(:);

end
