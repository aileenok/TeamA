function [bestCandidate, simulinkCmd, plannerResult] = plannerStep( ...
    track, ego, opponents, vehicle, decision, currentAction)
% plannerStep
% 한 번의 tactical planning cycle을 수행한다.
%
% 처리 흐름:
%   1. Candidate action 생성
%   2. Hard constraint 및 cost 평가
%   3. Valid candidate 중 best candidate 선택
%   4. Simulink reference command 생성
%
% 입력:
%   track         : 전처리된 track 구조체
%   ego           : 현재 Ego 상태. 최소 필드 s, d, v 필요
%   opponents     : 현재 opponent 상태 구조체 배열
%   vehicle       : vehicleParams 결과
%   decision      : decisionParams 결과
%   currentAction : 직전 action. tie-break에 사용
%
% 출력:
%   bestCandidate : 선택된 candidate. invalid 시 빈 struct
%   simulinkCmd   : Simulink command. invalid 시 빈 struct
%   plannerResult : 전체 진단 결과
%
% plannerResult 주요 필드:
%   valid, reason, currentAction, nextAction
%   decisionInfo, candidates, evaluatedCandidates
%   costTable, costResults
%   bestIndex, bestEvaluation, selectionInfo

arguments
    track struct
    ego struct
    opponents (:,1) struct
    vehicle struct
    decision struct
    currentAction string = "MAINTAIN_LINE"
end

%% 1. 입력 상태 검사
requiredEgoFields = ["s", "d", "v"];

for i = 1:numel(requiredEgoFields)
    fieldName = requiredEgoFields(i);

    if ~isfield(ego, fieldName)
        error("ego에 필수 필드 '%s'가 없습니다.", fieldName);
    end

    value = double(ego.(fieldName));

    if ~isscalar(value) || ~isfinite(value)
        error("ego.%s는 유한한 scalar여야 합니다.", fieldName);
    end
end

supportedActions = [ ...
    "MAINTAIN_LINE", ...
    "OVERTAKE_INSIDE", ...
    "OVERTAKE_OUTSIDE", ...
    "RETURN_TO_LINE", ...
    "EMERGENCY_STOP" ...
    ];

if ~ismember(currentAction, supportedActions)
    error("지원하지 않는 currentAction입니다: %s", currentAction);
end

%% 2. Candidate 생성
[candidates, decisionInfo] = generateCandidateActions( ...
    track, ...
    ego, ...
    opponents, ...
    decision, ...
    vehicle);

%% 3. Hard constraint 및 cost 평가
[costTable, costResults] = evaluateAllCandidateCosts( ...
    candidates, ...
    ego, ...
    opponents, ...
    track, ...
    vehicle, ...
    decision);

%% 4. Candidate에 evaluation 결과 연결
evaluatedCandidates = candidates;

for i = 1:numel(evaluatedCandidates)
    evaluatedCandidates(i).evaluation = costResults(i);
end

%% 5. Best candidate 선택
[bestCandidate, bestIndex, selectionInfo] = selectBestCandidate( ...
    candidates, ...
    costTable, ...
    currentAction, ...
    decision);

%% 6. 공통 결과 저장
plannerResult.valid = false;
plannerResult.reason = string(selectionInfo.reason);

plannerResult.currentAction = currentAction;
plannerResult.nextAction = "NONE";

plannerResult.decisionInfo = decisionInfo;
plannerResult.candidates = candidates;
plannerResult.evaluatedCandidates = evaluatedCandidates;

plannerResult.costTable = costTable;
plannerResult.costResults = costResults;

plannerResult.bestIndex = bestIndex;
plannerResult.bestEvaluation = struct();
plannerResult.selectionInfo = selectionInfo;

%% 7. 모든 candidate가 invalid인 경우
if isnan(bestIndex)
    bestCandidate = struct();
    simulinkCmd = struct();

    plannerResult.valid = false;
    plannerResult.reason = string(selectionInfo.reason);
    return;
end

%% 8. 선택된 candidate에 evaluation 연결
bestEvaluation = costResults(bestIndex);
bestCandidate.evaluation = bestEvaluation;

if ~bestEvaluation.valid
    error( ...
        "selectBestCandidate가 invalid candidate를 반환했습니다: %s", ...
        string(bestCandidate.name));
end

%% 9. Simulink command 생성
simulinkCmd = buildSimulinkDecisionCommand( ...
    bestCandidate, ...
    decision);

%% 10. 최종 결과
plannerResult.valid = true;
plannerResult.reason = string(selectionInfo.reason);
plannerResult.nextAction = string(bestCandidate.name);
plannerResult.bestEvaluation = bestEvaluation;

end
