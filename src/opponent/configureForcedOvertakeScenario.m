function [opponents, scenarioInfo] = ...
    configureForcedOvertakeScenario(opponents, track, ego)
% configureForcedOvertakeScenario
% 재현 가능한 추월 통합시험용 opponent 배치
%
% Opponent 1:
%   Ego 전방 80 m, centerline, 저속
%
% Opponent 2/3:
%   이번 추월 시험을 방해하지 않도록 충분히 멀리 배치

arguments
    opponents (:,1) struct
    track struct
    ego struct
end

if numel(opponents) < 3
    error("강제 추월 시험에는 opponent 3대가 필요합니다.");
end

gap = [
    80.0
    700.0
    1200.0
    ];

d = [
    0.0
    1.8
    -1.8
    ];

v = [
    52.0
    60.0
    60.0
    ];

for i = 1:3

    opponents(i).s = mod( ...
        ego.s + gap(i), ...
        track.length);

    opponents(i).d = d(i);
    opponents(i).v = v(i);

    % 속도 변동 없이 deterministic하게 진행
    opponents(i).behaviorType = "constant";

    opponents(i).position = ...
        frenetToGlobalCustom( ...
        track, ...
        opponents(i).s, ...
        opponents(i).d);

    opponents(i).history.s = opponents(i).s;
    opponents(i).history.d = opponents(i).d;
    opponents(i).history.v = opponents(i).v;
    opponents(i).history.x = opponents(i).position(1);
    opponents(i).history.y = opponents(i).position(2);

    opponents(i).distanceTravelled = 0.0;
    opponents(i).completedLaps = 0;
    opponents(i).hasFinished = false;
    opponents(i).finishTime = NaN;
end

scenarioInfo.name = "forced_overtake";

scenarioInfo.leadOpponentId = opponents(1).id;
scenarioInfo.leadOpponentName = string(opponents(1).name);

scenarioInfo.initialLeadGap = gap(1);
scenarioInfo.leadSpeed = v(1);

scenarioInfo.passClearance = 10.0;  % [m]
scenarioInfo.laneDepartureThreshold = 1.5;  % [m]

end