function [ego, progress] = updateEgoFromSimulinkFeedback( ...
    ego, feedback, track)
% updateEgoFromSimulinkFeedback
% Simulink에서 추출한 실제 상태를 다음 plannerStep의 Ego 상태로 반영한다.
%
% plannerStep이 직접 사용하는 핵심 필드:
%   ego.s, ego.d, ego.v
%
% 실제 global state도 함께 보존:
%   ego.position, ego.yaw

arguments
    ego struct
    feedback struct
    track struct
end

requiredFeedbackFields = [ ...
    "x", "y", "yaw", "v", "s", "d" ...
    ];

for i = 1:numel(requiredFeedbackFields)
    fieldName = requiredFeedbackFields(i);

    if ~isfield(feedback, fieldName)
        error( ...
            "feedback에 필수 필드 '%s'가 없습니다.", ...
            fieldName);
    end
end

oldS = double(ego.s);
newS = double(feedback.s);

% 한 segment에서 track 반 바퀴 이상 움직이지 않는다는 전제하에
% lap 경계에서도 올바른 signed progress를 계산한다.
signedProgress = mod( ...
    newS - oldS + 0.5 * track.length, ...
    track.length) ...
    - 0.5 * track.length;

if signedProgress < -1.0
    warning( ...
        "Ego Frenet s가 뒤로 %.3f m 이동한 것으로 계산되었습니다.", ...
        abs(signedProgress));
end

progress = max(signedProgress, 0.0);

ego.s = newS;
ego.d = double(feedback.d);
ego.v = double(feedback.v);

ego.position = [ ...
    double(feedback.x), ...
    double(feedback.y) ...
    ];

ego.yaw = double(feedback.yaw);

if isfield(feedback, "trackYaw")
    ego.trackYaw = double(feedback.trackYaw);
end

if isfield(feedback, "headingRelativeToTrack")
    ego.headingRelativeToTrack = ...
        double(feedback.headingRelativeToTrack);
end

if ~isfield(ego, "distanceTravelled") || ...
        ~isscalar(ego.distanceTravelled) || ...
        ~isfinite(ego.distanceTravelled)
    ego.distanceTravelled = 0.0;
end

ego.distanceTravelled = ego.distanceTravelled + progress;
ego.completedLaps = floor(ego.distanceTravelled / track.length);

if ~isfield(ego, "hasFinished")
    ego.hasFinished = false;
end

if ~isfield(ego, "finishTime")
    ego.finishTime = NaN;
end

% 기존 history 구조가 있으면 실제 상태를 이어서 저장한다.
if ~isfield(ego, "history") || ~isstruct(ego.history)
    ego.history = struct();
end

ego.history.s = appendHistoryValue(ego.history, "s", ego.s);
ego.history.d = appendHistoryValue(ego.history, "d", ego.d);
ego.history.v = appendHistoryValue(ego.history, "v", ego.v);
ego.history.x = appendHistoryValue(ego.history, "x", ego.position(1));
ego.history.y = appendHistoryValue(ego.history, "y", ego.position(2));

end


function values = appendHistoryValue(history, fieldName, newValue)
% history field가 있으면 column vector 뒤에 추가한다.

if isfield(history, fieldName)
    values = history.(fieldName)(:);
else
    values = zeros(0,1);
end

values(end+1,1) = double(newValue);

end
