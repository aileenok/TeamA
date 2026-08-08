function [candidates, decisionInfo] = generateCandidateActions( ...
    track, ...
    ego, ...
    opponents, ...
    decision, ...
    vehicle)
% generateCandidateActions
% 4개 candidate action 생성
%
% Action set:
%   1. MAINTAIN_LINE
%   2. OVERTAKE_INSIDE
%   3. OVERTAKE_OUTSIDE
%   4. RETURN_TO_LINE

arguments
    track struct
    ego struct
    opponents (:,1) struct
    decision struct
    vehicle struct
end

%% 1. Lead vehicle 탐색
leadInfo = findLeadOpponentForDecision( ...
    ego, opponents, track, decision);

%% 2. Rear vehicle 탐색
rearInfo = findRearOpponentForDecision( ...
    ego, opponents, track, decision);

%% 3. Inside / outside targetD 계산
sideInfo = determineOvertakeSideTargets( ...
    track, ...
    ego, ...
    leadInfo, ...
    decision, ...
    vehicle);

%% 4. Action별 candidate 생성
candidateCells = cell(4, 1);

candidateCells{1} = createMaintainLineTrajectory( ...
    track, ego, leadInfo, decision, vehicle);

candidateCells{2} = createOvertakeInsideTrajectory( ...
    track, ego, leadInfo, sideInfo, decision, vehicle);

candidateCells{3} = createOvertakeOutsideTrajectory( ...
    track, ego, leadInfo, sideInfo, decision, vehicle);

candidateCells{4} = createReturnToLineTrajectory( ...
    track, ego, leadInfo, decision, vehicle);

%% 기준 라인 복귀가 이미 완료됐으면 RETURN 후보 비활성화
if candidateCells{4}.alreadyNearReferenceLine

    candidateCells{4}.isValid = false;
    candidateCells{4}.reason = ...
        "action unavailable: already near reference line";
end

%% 5. 앞차가 없으면 새로운 OVERTAKE 금지
if ~leadInfo.hasLead

    candidateCells{2}.isValid = false;
    candidateCells{2}.reason = ...
        "action unavailable: no lead vehicle";

    candidateCells{3}.isValid = false;
    candidateCells{3}.reason = ...
        "action unavailable: no lead vehicle";
end

%% 6. 뒤차가 가까우면 RETURN_TO_LINE 금지
rearBlocksReturn = false;

if rearInfo.hasRear

    rearNearReturnCorridor = ...
        abs( ...
            rearInfo.vehicle.d ...
            - decision.returnD) ...
        < decision.returnCorridorHalfWidth;

    rearTooClose = ...
        rearInfo.gap ...
        < decision.returnMinRearGap;

    rearBlocksReturn = ...
        rearNearReturnCorridor ...
        && rearTooClose;
end

if rearBlocksReturn && candidateCells{4}.isValid

    candidateCells{4}.isValid = false;

    candidateCells{4}.reason = string(sprintf( ...
        "return unavailable: rear vehicle %s too close, gap = %.2f m", ...
        rearInfo.rearName, ...
        rearInfo.gap));
end

%% 7. Track boundary check + collision check
for i = 1:numel(candidateCells)

    candidate = candidateCells{i};

    candidate = checkCandidateTrackBounds( ...
        candidate, track, decision);

    candidate = checkCandidateCollision( ...
        candidate, opponents, track, decision);

    candidates(i,1) = candidate;
end

%% 8. decisionInfo 저장
decisionInfo.leadInfo = leadInfo;
decisionInfo.rearInfo = rearInfo;
decisionInfo.sideInfo = sideInfo;

% 디버깅용
decisionInfo.rearBlocksReturn = rearBlocksReturn;

end