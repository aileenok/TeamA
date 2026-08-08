function candidate = createReturnToLineTrajectory( ...
    track, ego, leadInfo, decision, vehicle)
% createReturnToLineTrajectory
% RETURN_TO_LINE 후보 생성
%
% 의미:
%   추월 후 기준 라인으로 복귀한다.
%   현재는 기준 라인을 d = 0으로 둔다.
%
% 복귀 완료 조건:
%   1. Ego가 기준 라인 근처에 있고
%   2. Ego heading이 track heading과 충분히 정렬되어 있어야 한다.
%
% 중요:
%   프로젝트의 실제 Ego field 이름은
%   ego.headingRelativeToTrack 이다.
%   ego.relativeHeading 이 아니다.

arguments
    track struct
    ego struct
    leadInfo struct
    decision struct
    vehicle struct
end

%% 1. RETURN 목표값

targetD = decision.returnD;

% 복귀 중에도 앞차가 가까우면 속도 조절이 필요하므로
% MAINTAIN_LINE의 속도 정책을 같이 사용한다.
[targetV, speedMode] = computeMaintainTargetSpeed( ...
    ego, leadInfo, decision);

%% 2. Candidate trajectory 생성

candidate = createCandidateTrajectory( ...
    track, ...
    ego, ...
    "RETURN_TO_LINE", ...
    targetD, ...
    targetV, ...
    decision, ...
    vehicle);

candidate.speedMode = speedMode;

%% 3. RETURN_TO_LINE 완료 판정

nearReferenceLine = ...
    abs(ego.d - decision.returnD) ...
    < decision.returnLineTolerance;

% 실제 closed-loop feedback에서 저장되는 field:
%   ego.headingRelativeToTrack
%
% globalPoseToFrenetCustom에서
% yaw - trackYaw를 [-pi, pi] 범위로 계산해 저장한다.
if isfield(ego, "headingRelativeToTrack") && ...
        isscalar(ego.headingRelativeToTrack) && ...
        isfinite(ego.headingRelativeToTrack)

    headingError = double(ego.headingRelativeToTrack);

elseif isfield(ego, "yaw") && ...
        isfield(ego, "trackYaw") && ...
        isscalar(ego.yaw) && ...
        isscalar(ego.trackYaw) && ...
        isfinite(ego.yaw) && ...
        isfinite(ego.trackYaw)

    % 혹시 headingRelativeToTrack가 없더라도
    % yaw와 trackYaw가 있으면 동일한 값을 직접 계산한다.
    headingError = atan2( ...
        sin(double(ego.yaw) - double(ego.trackYaw)), ...
        cos(double(ego.yaw) - double(ego.trackYaw)));

else
    % 초기/비폐루프 테스트와의 호환성을 위한 fallback.
    % heading 정보를 전혀 얻을 수 없는 경우에는 위치 조건만 사용한다.
    headingError = NaN;
end

if isfinite(headingError)

    headingAligned = ...
        abs(headingError) ...
        < decision.returnHeadingTolerance;

else
    headingAligned = true;
end

candidate.alreadyNearReferenceLine = ...
    nearReferenceLine ...
    && headingAligned;

%% 4. 디버깅용 정보 저장

candidate.returnNearReferenceLine = nearReferenceLine;
candidate.returnHeadingError = headingError;
candidate.returnHeadingAligned = headingAligned;

end
