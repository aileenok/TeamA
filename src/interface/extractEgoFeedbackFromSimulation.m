function feedback = extractEgoFeedbackFromSimulation(simOut, track)
% extractEgoFeedbackFromSimulation
% SimulationOutput의 마지막 실제 Ego 상태를 추출하고 Frenet으로 변환한다.
%
% 필수 로그:
%   xEgoLog, yEgoLog, yawEgoRadLog, vEgoLog
%
% 출력:
%   feedback.time
%   feedback.x, feedback.y, feedback.yaw, feedback.v
%   feedback.s, feedback.d
%   feedback.trackYaw, feedback.headingRelativeToTrack

arguments
    simOut (1,1) Simulink.SimulationOutput
    track struct
end

requiredLogs = [ ...
    "xEgoLog", ...
    "yEgoLog", ...
    "yawEgoRadLog", ...
    "vEgoLog" ...
    ];

availableLogs = string(who(simOut));
missingLogs = setdiff(requiredLogs, availableLogs);

if ~isempty(missingLogs)
    error( ...
        "SimulationOutput에 필요한 Ego 로그가 없습니다: %s", ...
        strjoin(missingLogs, ", "));
end

xTS = get(simOut, "xEgoLog");
yTS = get(simOut, "yEgoLog");
yawTS = get(simOut, "yawEgoRadLog");
vTS = get(simOut, "vEgoLog");

feedback.time = double(xTS.Time(end));
feedback.x = double(xTS.Data(end));
feedback.y = double(yTS.Data(end));
feedback.yaw = double(yawTS.Data(end));
feedback.v = double(vTS.Data(end));

values = [ ...
    feedback.time; ...
    feedback.x; ...
    feedback.y; ...
    feedback.yaw; ...
    feedback.v ...
    ];

if any(~isfinite(values))
    error("최종 Ego feedback에 NaN 또는 Inf가 포함되어 있습니다.");
end

frenet = globalPoseToFrenetCustom( ...
    track, ...
    feedback.x, ...
    feedback.y, ...
    feedback.yaw);

feedback.s = double(frenet.s);
feedback.d = double(frenet.d);
feedback.trackYaw = double(frenet.trackYaw);
feedback.headingRelativeToTrack = ...
    double(frenet.headingRelativeToTrack);
feedback.projectionX = double(frenet.projectionX);
feedback.projectionY = double(frenet.projectionY);
feedback.segmentIndex = double(frenet.segmentIndex);

end
