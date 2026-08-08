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
% 현재 속도와 candidate target 속도를 기준으로 제동거리,
% 재계획 반응거리, 추가 buffer를 계산하여 look-ahead를 결정한다.

curvatureSafetyFactor = 0.90;
frictionPlanningTarget = 1.00;

%% Planning deceleration

planningDecel = decision.planningDecel;

if isfield(decision, "envelopeDecel")
    envelopeDecel = decision.envelopeDecel;
else
    envelopeDecel = planningDecel;
end

if isfield(decision, "recoveryDecel")
    recoveryDecel = decision.recoveryDecel;
else
    recoveryDecel = planningDecel;
end

if isfield(decision, "catchUpGain")
    catchUpGain = decision.catchUpGain;
else
    catchUpGain = 0.0;
end

if isfield(decision, "speedTrackingMargin")
    speedTrackingMargin = decision.speedTrackingMargin;
else
    speedTrackingMargin = 0.0;
end

if isfield(decision, "safetyMinSpeed")
    safetyMinSpeed = decision.safetyMinSpeed;
else
    safetyMinSpeed = 1.0;
end

planningDecel = min( ...
    max(planningDecel, 0.1), ...
    vehicle.maxDecel);

envelopeDecel = min( ...
    max(envelopeDecel, 0.1), ...
    planningDecel);

recoveryDecel = min( ...
    max(recoveryDecel, planningDecel), ...
    vehicle.maxDecel);

%% Dynamic curvature look-ahead

% 추월 후보는 현재 Ego 속도보다 높은 targetV를 가질 수 있으므로
% 현재 속도와 목표 속도 중 큰 값을 기준으로 look-ahead를 계산한다.
planningReferenceSpeed = max( ...
    ego.v, ...
    min(targetV, decision.maxCandidateSpeed));

% Look-ahead 거리 계산용 보수적인 코너 기준 속도
lookaheadTargetSpeed = max( ...
    decision.curvatureLookaheadTargetSpeed, ...
    safetyMinSpeed);

% 계획 기준 속도에서 코너 기준 속도까지 감속하는 데 필요한 거리
curvatureBrakingDistance = max( ...
    planningReferenceSpeed^2 ...
    - lookaheadTargetSpeed^2, ...
    0.0) ...
    / (2.0 * max(envelopeDecel, 0.1));

% 재계획 및 controller 반응 동안 이동하는 거리
curvatureReactionDistance = ...
    planningReferenceSpeed ...
    * decision.curvatureLookaheadReactionTime;

% 제동거리 + 반응거리 + 추가 여유거리
dynamicLookaheadDistance = ...
    curvatureBrakingDistance ...
    + curvatureReactionDistance ...
    + decision.curvatureLookaheadBuffer;

% 현재 candidate horizon 전체를 포함하기 위한 거리
candidateHorizonDistance = ...
    decision.maxCandidateSpeed ...
    * decision.horizon;

% 최종 look-ahead 거리
curvatureLookaheadDistance = max([ ...
    decision.cornerLookaheadDistance, ...
    candidateHorizonDistance, ...
    dynamicLookaheadDistance]);

lookaheadStep = 2.0;

[envelopeS, envelopeSpeedLimit] = ...
    buildCurvatureSpeedEnvelope( ...
        ego.s, ...
        track, ...
        vehicle, ...
        envelopeDecel, ...
        curvatureSafetyFactor, ...
        frictionPlanningTarget, ...
        curvatureLookaheadDistance, ...
        lookaheadStep);

% 실제 controller 추종 오차를 고려해 envelope를 보수적으로 낮춘다.
envelopeSpeedLimit = max( ...
    envelopeSpeedLimit - speedTrackingMargin, ...
    safetyMinSpeed);

% 현재 속도가 시작점 envelope보다 빠르면 추가 감속을 적용한다.
initialEnvelopeSpeed = envelopeSpeedLimit(1);

speedGap = max( ...
    ego.v - initialEnvelopeSpeed, ...
    0.0);

effectivePlanningDecel = min( ...
    planningDecel + catchUpGain * speedGap, ...
    recoveryDecel);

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

    %% Track curvature
    referenceCurvature = ...
        interpolatePeriodicTrackCurvature( ...
        track, ...
        s);

    %% 장거리 centerline speed envelope
    trackEnvelopeSpeedLimit = interp1( ...
        envelopeS, ...
        envelopeSpeedLimit, ...
        sUnwrapped, ...
        "linear", ...
        "extrap");

    %% 현재 candidate의 실제 x/y geometry
    [xIteration, yIteration] = ...
        convertFrenetPathToGlobal( ...
        track, ...
        s, ...
        d);

    [~, pathCurvatureIteration] = ...
        computePathGeometry( ...
        xIteration, ...
        yIteration);

    %% Candidate 자체 curvature에 의한 local speed limit
    curvatureFloor = 1.0e-5;

    lateralAccelPlanningLimit = ...
        curvatureSafetyFactor ...
        * vehicle.maxLateralAccel;

    pathCurvatureSpeedLimit = sqrt( ...
        lateralAccelPlanningLimit ./ ...
        max( ...
        abs(pathCurvatureIteration), ...
        curvatureFloor));

    %% 장거리 track limit + 실제 candidate geometry limit 중 더 보수적인 값
    curvatureSpeedLimit = min( ...
        trackEnvelopeSpeedLimit, ...
        pathCurvatureSpeedLimit);

    vDesired = min( ...
        vCommand, ...
        curvatureSpeedLimit);

    %% Friction 계산에서도 실제로 더 큰 curvature를 사용
    planningCurvature = max( ...
        abs(referenceCurvature), ...
        abs(pathCurvatureIteration));

    % combined longitudinal/lateral utilization을 고려해
    % acceleration 및 deceleration을 제한한다.
    vNew = applyFrictionAwareAccelerationLimits( ...
        vDesired, ...
        ego.v, ...
        decision.dt, ...
        planningCurvature, ...
        vehicle, ...
        effectivePlanningDecel, ...
        frictionPlanningTarget, ...
        safetyMinSpeed, ...
        decision.maxCandidateSpeed);

    if max(abs(vNew - v)) < speedConvergenceTolerance
        v = vNew;
        break;
    end

    v = vNew;
end

%% 6. 최종 speed profile로 s 재계산

s = integrateSpeedToTrackProgress( ...
    ego.s, ...
    v, ...
    decision.dt, ...
    track.length);

sUnwrapped = unwrapCandidateProgressFromInitialS( ...
    s, ...
    ego.s, ...
    track.length);

%% Track/reference curvature

referenceCurvature = ...
    interpolatePeriodicTrackCurvature( ...
    track, ...
    s);

trackEnvelopeSpeedLimit = interp1( ...
    envelopeS, ...
    envelopeSpeedLimit, ...
    sUnwrapped, ...
    "linear", ...
    "extrap");

%% 7. 최종 Frenet -> Global trajectory

[x, y] = ...
    convertFrenetPathToGlobal( ...
    track, ...
    s, ...
    d);

%% 8. 실제 candidate geometry의 yaw / curvature

[yaw, pathCurvature] = ...
    computePathGeometry( ...
    x, ...
    y);

curvatureFloor = 1.0e-5;

lateralAccelPlanningLimit = ...
    curvatureSafetyFactor ...
    * vehicle.maxLateralAccel;

pathCurvatureSpeedLimit = sqrt( ...
    lateralAccelPlanningLimit ./ ...
    max( ...
    abs(pathCurvature), ...
    curvatureFloor));

%% 최종 candidate speed limit

curvatureSpeedLimit = min( ...
    trackEnvelopeSpeedLimit, ...
    pathCurvatureSpeedLimit);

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
% Track 자체 curvature
candidate.referenceCurvature = ...
    referenceCurvature;

% 실제 생성된 candidate x/y trajectory curvature
candidate.pathCurvature = ...
    pathCurvature;

% 두 제한을 나눠서 디버깅
candidate.trackEnvelopeSpeedLimit = ...
    trackEnvelopeSpeedLimit;

candidate.pathCurvatureSpeedLimit = ...
    pathCurvatureSpeedLimit;

% 실제로 사용한 최종 speed limit
candidate.curvatureSpeedLimit = ...
    curvatureSpeedLimit;
candidate.curvatureSafetyFactor = curvatureSafetyFactor;
candidate.frictionPlanningTarget = frictionPlanningTarget;
candidate.curvatureLookaheadDistance = curvatureLookaheadDistance;

candidate.curvatureBrakingDistance = ...
    curvatureBrakingDistance;

candidate.curvatureReactionDistance = ...
    curvatureReactionDistance;

candidate.dynamicLookaheadDistance = ...
    dynamicLookaheadDistance;

candidate.candidateHorizonDistance = ...
    candidateHorizonDistance;

candidate.curvatureLookaheadTargetSpeed = ...
    lookaheadTargetSpeed;

candidate.curvaturePlanningReferenceSpeed = ...
    planningReferenceSpeed;

candidate.envelopeDecel = envelopeDecel;
candidate.planningDecel = planningDecel;
candidate.recoveryDecel = recoveryDecel;

candidate.speedTrackingMargin = speedTrackingMargin;
candidate.initialEnvelopeSpeed = initialEnvelopeSpeed;
candidate.initialSpeedGap = speedGap;
candidate.effectivePlanningDecel = effectivePlanningDecel;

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

% 0807 RETURN_TO_LINE 완료 판정 디버깅용
% 모든 candidate에 동일 field를 만들어 struct 형식을 통일한다.
candidate.returnNearReferenceLine = false;
candidate.returnHeadingError = NaN;
candidate.returnHeadingAligned = false;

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
    initialS, track, vehicle, envelopeDecel, ...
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

sWrapped = mod( ...
    sEnvelope, ...
    trackLength);

%% 실제 Frenet centerline geometry로 curvature 생성

zeroD = zeros(size(sWrapped));

[xEnvelope, yEnvelope] = ...
    convertFrenetPathToGlobal( ...
    track, ...
    sWrapped, ...
    zeroD);

[~, kappa] = ...
    computePathGeometry( ...
    xEnvelope, ...
    yEnvelope);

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
        envelopeDecel * aXUtilBudget;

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
    max(initialSpeed, 0.0), ...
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

function [x, y] = convertFrenetPathToGlobal(track, s, d)

N = numel(s);

x = zeros(N,1);
y = zeros(N,1);

for k = 1:N

    position = frenetToGlobalCustom( ...
        track, ...
        s(k), ...
        d(k));

    x(k) = position(1);
    y(k) = position(2);
end

end

function [yaw, curvature] = computePathGeometry(x, y)

x = double(x(:));
y = double(y(:));

N = numel(x);

if N < 3
    error( ...
        "Path geometry 계산에는 최소 3개의 점이 필요합니다.");
end

%% Heading
dx = gradient(x);
dy = gradient(y);

yaw = unwrap( ...
    atan2(dy, dx));

%% Arc length
pathS = [ ...
    0; ...
    cumsum( ...
    hypot( ...
    diff(x), ...
    diff(y))) ...
    ];

dS = gradient(pathS);

dS(abs(dS) < 1.0e-6) = 1.0e-6;

%% Signed curvature
curvature = ...
    gradient(yaw) ./ dS;

% 직접 x/y 2차미분을 사용하는 대신
% yaw / arc-length 기반 curvature를 약하게 smoothing
curvature = movmean( ...
    curvature, ...
    3, ...
    "Endpoints", ...
    "shrink");

yaw = yaw(:);
curvature = curvature(:);

end