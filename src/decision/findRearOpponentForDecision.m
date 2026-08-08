function rearInfo = findRearOpponentForDecision( ...
    ego, opponents, track, decision)

rearInfo.hasRear = false;
rearInfo.rearIndex = NaN;
rearInfo.rearName = "";
rearInfo.vehicle = [];
rearInfo.gap = inf;
rearInfo.closingSpeed = 0.0;

minGap = inf;

for i = 1:numel(opponents)

    % Ego 기준 뒤쪽 거리
    rearGap = mod( ...
        ego.s - opponents(i).s, ...
        track.length);

    if rearGap < 1.0e-6
        continue;
    end

    if rearGap > decision.rearLookBehindDistance
        continue;
    end

    if rearGap < minGap
        minGap = rearGap;
        rearIndex = i;
    end
end

if ~exist("rearIndex", "var")
    return;
end

rearVehicle = opponents(rearIndex);

rearInfo.hasRear = true;
rearInfo.rearIndex = rearIndex;
rearInfo.rearName = string(rearVehicle.name);
rearInfo.vehicle = rearVehicle;
rearInfo.gap = minGap;

% 양수면 뒤차가 Ego를 따라잡는 상태
rearInfo.closingSpeed = ...
    rearVehicle.v - ego.v;

end