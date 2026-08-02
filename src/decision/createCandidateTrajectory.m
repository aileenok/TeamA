function candidate = createCandidateTrajectory( ...
    track, ego, actionName, targetD, targetV, decision, vehicle)
% createCandidateTrajectory
% actionName, targetD, targetV를 받아서 time-based candidate trajectory 생성
%
% 출력 candidate 필드:
%   name, time, s, d, v, x, y, yaw, xy
%   targetD, targetV
%   isValid, reason
%   collision 관련 필드
%   cost 관련 필드
%
% 속도 계획:
%   1. targetV 기반 기본 speed command 생성
%   2. candidate horizon보다 긴 track curvature look-ahead 생성
%   3. 횡가속도 한계와 friction utilization을 함께 고려한 속도 envelope 생성
%   4. 실제 Ego 속도에서 시작하며 combined acceleration limit를 만족하도록 보정
%   5. 최종 v를 다시 적분하여 s, x, y, yaw 생성

arguments
    track struct
    ego struct
    actionName string
    targetD (1,1) double
    targetV (1,1) double
    decision struct
    vehicle struct
end

%% 1. 시간축 생성
t = (0:decision.dt:decision.horizon)';
N = length(t);

if N < 3
    error("Candidate trajectory에는 최소 3개 이상의 trajectory point가 필요합니다.");
end

%% 2. lateral offset d 생성
laneChangeTime = min(decision.laneChangeTime, decision.horizon);

alphaD = min(t / max(laneChangeTime, eps), 1.0);
blendD = 3 * alphaD.^2 - 2 * alphaD.^3;

d = ego.d + (targetD - ego.d) .* blendD;

%% 3. 기본 speed command 생성
targetV = min( ...
    max(targetV, decision.minCandidateSpeed), ...
    decision.maxCandidateSpeed);

speedTransitionTime = min( ...
    decision.speedTransitionTime, ...
    decision.horizon);

alphaV = min(t / max(speedTransitionTime, eps), 1.0);
blendV = 3 * alphaV.^2 - 2 * alphaV.^3;

vCommand = ego.v + (targetV - ego.v) .* blendV;

vCommand = min( ...
    max(vCommand, decision.minCandidateSpeed), ...
    decision.maxCandidateSpeed);

% 첫 sample은 실제 Ego 속도와 정확히 일치시킨다.
vCommand(1) = ego.v;

%% 4. 장거리 curvature speed envelope 생성
%
% Candidate horizon이 3초여도 코너 감속은 그보다 일찍 시작해야 한다.
% 따라서 최소 300 m 또는 candidate가 예상하는 거리보다 150 m 더 멀리 본다.

curvatureSafetyFactor = 0.90;
frictionPlanningTarget = 1.00;

if isfield(decision, "planningDecel")
    planningDecel = decision.planningDecel;
else
    planningDecel = min(vehicle.maxDecel, 3.5);
end

planningDecel = min( ...
    max(planningDecel, 0.1), ...
    vehicle.maxDecel);

candidateDistanceEstimate = ...
    decision.maxCandidateSpeed * decision.horizon;

curvatureLookaheadDistance = max( ...
    300.0, ...
    candidateDistanceEstimate + 150.0);

lookaheadStep = 2.0;

[envelopeS, envelopeSpeedLimit] = ...
    buildCurvatureSpeedEnvelope( ...
        ego.s, ...
        track, ...
        vehicle, ...
        planningDecel, ...
        curvatureSafetyFactor, ...
        frictionPlanningTarget, ...
        curvatureLookaheadDistance, ...
        lookaheadStep);

%% 5. v-s 반복 계산
%
% v가 바뀌면 같은 time horizon에서 도달하는 s도 바뀐다.
% 따라서 v -> s -> speed envelope -> v 순서를 반복한다.

maximumIterations = 8;
speedConvergenceTolerance = 1.0e-3;

v = vCommand;

for iteration = 1:maximumIterations

    s = integrateSpeedToTrackProgress( ...
        ego.s, ...
        v, ...
        decision.dt, ...
        track.length);

    sUnwrapped = unwrapCandidateProgressFromInitialS( ...
        s, ...
        ego.s, ...
        track.length);

    referenceCurvature = interpolatePeriodicTrackCurvature( ...
        track, ...
        s);

    curvatureSpeedLimit = interp1( ...
        envelopeS, ...
        envelopeSpeedLimit, ...
        sUnwrapped, ...
        "linear", ...
        "extrap");

    vDesired = min(vCommand, curvatureSpeedLimit);

    % combined longitudinal/lateral utilization을 고려해
    % acceleration 및 deceleration을 제한한다.
    vNew = applyFrictionAwareAccelerationLimits( ...
        vDesired, ...
        ego.v, ...
        decision.dt, ...
        referenceCurvature, ...
        vehicle, ...
        planningDecel, ...
        frictionPlanningTarget, ...
        decision.minCandidateSpeed, ...
        decision.maxCandidateSpeed);

    if max(abs(vNew - v)) < speedConvergenceTolerance
        v = vNew;
        break;
    end

    v = vNew;
end

%% 6. 최종 speed profile로 s와 speed limit 재계산
s = integrateSpeedToTrackProgress( ...
    ego.s, ...
    v, ...
    decision.dt, ...
    track.length);

sUnwrapped = unwrapCandidateProgressFromInitialS( ...
    s, ...
    ego.s, ...
    track.length);

referenceCurvature = interpolatePeriodicTrackCurvature( ...
    track, ...
    s);

curvatureSpeedLimit = interp1( ...
    envelopeS, ...
    envelopeSpeedLimit, ...
    sUnwrapped, ...
    "linear", ...
    "extrap");

%% 7. Frenet -> Global 변환
x = zeros(N, 1);
y = zeros(N, 1);

for k = 1:N
    position = frenetToGlobalCustom(track, s(k), d(k));

    x(k) = position(1);
    y(k) = position(2);
end

%% 8. Global trajectory의 reference yaw 계산
dxdt = gradient(x, t);
dydt = gradient(y, t);

yaw = atan2(dydt, dxdt);
yaw = unwrap(yaw);

%% 9. candidate 구조체 생성
candidate.name = actionName;
candidate.time = t;

candidate.s = s;
candidate.d = d;
candidate.v = v;

candidate.x = x;
candidate.y = y;
candidate.yaw = yaw;
candidate.xy = [x, y];

candidate.targetD = targetD;
candidate.targetV = targetV;

% 속도 계획 디버깅용 필드
candidate.referenceCurvature = referenceCurvature;
candidate.curvatureSpeedLimit = curvatureSpeedLimit;
candidate.curvatureSafetyFactor = curvatureSafetyFactor;
candidate.frictionPlanningTarget = frictionPlanningTarget;
candidate.curvatureLookaheadDistance = curvatureLookaheadDistance;

candidate.planningDecel = planningDecel;

candidate.isValid = true;
candidate.reason = "valid";

%% 10. collision 관련 기본값
candidate.collisionRisk = false;
candidate.collisionOpponentIndex = NaN;
candidate.collisionOpponentName = "";
candidate.collisionTime = NaN;
candidate.minCollisionSGap = inf;
candidate.minCollisionDGap = inf;

%% 11. cost 관련 기본값
candidate.costCollision = NaN;
candidate.costProgress = NaN;
candidate.costTrack = NaN;
candidate.costControl = NaN;
candidate.costSpeed = NaN;
candidate.totalCost = NaN;

%% 12. action별 추가 정보 기본값
candidate.speedMode = "";
candidate.cornerDirection = "";
candidate.kappaLookahead = NaN;
candidate.alreadyNearReferenceLine = false;

%% 13. track boundary 정보 기본값
candidate.leftLimit = [];
candidate.rightLimit = [];

%% 14. safety warning 정보 기본값
candidate.safetyRisk = false;
candidate.safetyOpponentIndex = NaN;
candidate.safetyOpponentName = "";
candidate.safetyTime = NaN;
candidate.warningSGap = inf;
candidate.warningDGap = inf;

end


function s = integrateSpeedToTrackProgress( ...
    initialS, v, dt, trackLength)
% Speed profile을 trapezoidal integration하여 wrapped track s를 생성한다.

N = numel(v);

s = zeros(N, 1);
s(1) = mod(initialS, trackLength);

for k = 2:N
    ds = 0.5 * (v(k-1) + v(k)) * dt;
    s(k) = mod(s(k-1) + ds, trackLength);
end

end


function [sEnvelope, vEnvelope] = buildCurvatureSpeedEnvelope( ...
    initialS, track, vehicle, planningDecel, ...
    lateralSafetyFactor, frictionTarget, ...
    lookaheadDistance, spatialStep)
% Candidate horizon보다 긴 거리에서 curvature-based speed envelope를 만든다.
%
% vEnvelope는:
%   - lateral acceleration limit
%   - 미래 코너까지의 braking feasibility
%   - combined friction utilization
% 을 함께 반영한다.

trackLength = double(track.length);
initialSWrapped = mod(double(initialS), trackLength);

sEnvelope = ( ...
    initialSWrapped:spatialStep: ...
    initialSWrapped + lookaheadDistance)';

if sEnvelope(end) < initialSWrapped + lookaheadDistance
    sEnvelope(end+1,1) = ...
        initialSWrapped + lookaheadDistance;
end

sWrapped = mod(sEnvelope, trackLength);

kappa = interpolatePeriodicTrackCurvature( ...
    track, ...
    sWrapped);

curvatureFloor = 1.0e-5;

lateralAccelPlanningLimit = ...
    lateralSafetyFactor * vehicle.maxLateralAccel;

vLateralLimit = sqrt( ...
    lateralAccelPlanningLimit ./ ...
    max(abs(kappa), curvatureFloor));

vEnvelope = vLateralLimit;

% 미래의 낮은 speed limit를 현재 방향으로 역전파한다.
for k = numel(vEnvelope)-1:-1:1

    ds = sEnvelope(k+1) - sEnvelope(k);

    % 다음 지점에서 필요한 횡가속도 utilization
    aYUtilNext = ...
        vEnvelope(k+1)^2 ...
        * abs(kappa(k+1)) ...
        / max(vehicle.maxLateralAccel, eps);

    aYUtilNext = min( ...
        max(aYUtilNext, 0.0), ...
        frictionTarget);

    % friction circle에서 남는 longitudinal utilization
    aXUtilBudget = sqrt( ...
        max( ...
            frictionTarget^2 - aYUtilNext^2, ...
            0.0));

    decelAvailable = ...
        planningDecel * aXUtilBudget;

    previousFeasibleSpeed = sqrt( ...
        max( ...
            vEnvelope(k+1)^2 + ...
            2.0 * decelAvailable * ds, ...
            0.0));

    vEnvelope(k) = min( ...
        vEnvelope(k), ...
        previousFeasibleSpeed);
end

end


function vLimited = applyFrictionAwareAccelerationLimits( ...
    vDesired, initialSpeed, dt, referenceCurvature, ...
    vehicle, planningDecel, frictionTarget, ...
    minSpeed, maxSpeed)
% 실제 Ego 속도에서 시작하며, 각 time step에서
% longitudinal/lateral combined utilization이 frictionTarget을
% 넘지 않도록 acceleration과 deceleration을 제한한다.

N = numel(vDesired);

vLimited = zeros(N, 1);

vLimited(1) = min( ...
    max(initialSpeed, minSpeed), ...
    maxSpeed);

for k = 2:N

    localKappa = max( ...
        abs(referenceCurvature(k-1)), ...
        abs(referenceCurvature(k)));

    % 현재 step에서 가능한 가장 큰 속도를 사용해
    % lateral utilization을 보수적으로 추정한다.
    unconstrainedAccelerationSpeed = ...
        vLimited(k-1) + vehicle.maxAccel * dt;

    speedForLateralEstimate = max( ...
        vLimited(k-1), ...
        min(vDesired(k), unconstrainedAccelerationSpeed));

    aYUtilEstimate = ...
        speedForLateralEstimate^2 ...
        * localKappa ...
        / max(vehicle.maxLateralAccel, eps);

    aYUtilEstimate = min( ...
        max(aYUtilEstimate, 0.0), ...
        frictionTarget);

    aXUtilBudget = sqrt( ...
        max( ...
            frictionTarget^2 - aYUtilEstimate^2, ...
            0.0));

    accelAvailable = ...
        vehicle.maxAccel * aXUtilBudget;

    decelAvailable = ...
        planningDecel * aXUtilBudget;

    minimumReachableSpeed = max( ...
        vLimited(k-1) - decelAvailable * dt, ...
        minSpeed);

    maximumReachableSpeed = min( ...
        vLimited(k-1) + accelAvailable * dt, ...
        maxSpeed);

    vLimited(k) = min( ...
        max(vDesired(k), minimumReachableSpeed), ...
        maximumReachableSpeed);
end

end


function kappaQuery = interpolatePeriodicTrackCurvature(track, sQuery)
% 닫힌 트랙의 curvature를 주기적으로 보간한다.

trackS = double(track.s(:));
trackKappa = double(track.curvature(:));
trackLength = double(track.length);

valid = isfinite(trackS) & isfinite(trackKappa);

trackS = trackS(valid);
trackKappa = trackKappa(valid);

if numel(trackS) < 3
    error("곡률 보간에는 최소 3개의 유효한 track point가 필요합니다.");
end

[trackS, order] = sort(trackS, "ascend");
trackKappa = trackKappa(order);

[trackS, uniqueIndex] = unique(trackS, "stable");
trackKappa = trackKappa(uniqueIndex);

trackStart = trackS(1);

endpointTolerance = max( ...
    1.0e-6, ...
    1.0e-8 * trackLength);

if numel(trackS) >= 3 && ...
        abs((trackS(end) - trackStart) - trackLength) ...
        <= endpointTolerance

    trackS(end) = [];
    trackKappa(end) = [];
end

sWrapped = mod( ...
    double(sQuery(:)) - trackStart, ...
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
    error("Track curvature 보간 결과에 NaN 또는 Inf가 있습니다.");
end

kappaQuery = kappaQuery(:);

end


function sUnwrapped = unwrapCandidateProgressFromInitialS( ...
    sWrapped, initialS, trackLength)
% Wrapped candidate.s를 initialS 기준의 연속 증가 거리로 변환한다.

sWrapped = double(sWrapped(:));
initialSWrapped = mod(double(initialS), trackLength);

sUnwrapped = zeros(size(sWrapped));
sUnwrapped(1) = initialSWrapped;

for k = 2:numel(sWrapped)

    deltaS = sWrapped(k) - sWrapped(k-1);

    if deltaS < -0.5 * trackLength
        deltaS = deltaS + trackLength;
    elseif deltaS > 0.5 * trackLength
        deltaS = deltaS - trackLength;
    end

    sUnwrapped(k) = ...
        sUnwrapped(k-1) + deltaS;
end

end
