function referenceInput = buildSimulinkReferenceInput( ...
    simulinkCmd, segmentStartTime, yawAnchor)
% buildSimulinkReferenceInput
% plannerStep의 simulinkCmd를 Simulink From Workspace 입력으로 변환한다.
%
% 입력:
%   simulinkCmd      : buildSimulinkDecisionCommand 출력 구조체
%   segmentStartTime : 이번 reference가 시작되는 절대 simulation time [s]
%   yawAnchor        : 선택 사항. 첫 reference yaw를 이 각도와 가장 가까운
%                      2*pi 동치각으로 맞춘다. 사용하지 않으면 NaN.
%
% 출력 referenceInput 주요 필드:
%   egoXRefTS, egoYRefTS, egoYawRefTS, egoVRefTS
%   egoCurvatureRefTS, egoReferenceTS
%   egoDecisionValid, egoActionCode, egoTargetD, egoTargetV
%   egoReferenceSampleTime, egoReferenceNumPoints
%   egoReferenceStartTime, egoReferenceStopTime
%
% 재계획 시에는 segmentStartTime을 현재 Operating Point 시간으로 넣는다.
% 예: 현재 시간이 1.0 s라면 새 timeseries 시간은 1.0~4.0 s가 된다.

arguments
    simulinkCmd struct
    segmentStartTime (1,1) double {mustBeFinite, mustBeNonnegative} = 0.0
    yawAnchor (1,1) double = NaN
end

%% 1. 필수 필드 검사
requiredFields = [ ...
    "timeRef", ...
    "xRef", ...
    "yRef", ...
    "yawRef", ...
    "vRef", ...
    "actionCode", ...
    "targetD", ...
    "targetV" ...
    ];

for i = 1:numel(requiredFields)
    fieldName = requiredFields(i);

    if ~isfield(simulinkCmd, fieldName)
        error( ...
            "simulinkCmd에 필수 필드 '%s'가 없습니다.", ...
            fieldName);
    end
end

%% 2. Reference를 column vector로 정리
rawTimeRef = double(simulinkCmd.timeRef(:));
xRef = double(simulinkCmd.xRef(:));
yRef = double(simulinkCmd.yRef(:));
yawRef = double(simulinkCmd.yawRef(:));
vRef = double(simulinkCmd.vRef(:));

numRefPoints = numel(rawTimeRef);

if numRefPoints < 2
    error("Reference point가 2개 미만입니다.");
end

if any(~isfinite(rawTimeRef)) || any(diff(rawTimeRef) <= 0)
    error("simulinkCmd.timeRef는 유한하고 엄격히 증가해야 합니다.");
end

referenceNames = ["xRef", "yRef", "yawRef", "vRef"];
referenceValues = {xRef, yRef, yawRef, vRef};

for i = 1:numel(referenceValues)
    values = referenceValues{i};

    if numel(values) ~= numRefPoints
        error( ...
            "%s 길이가 timeRef 길이와 다릅니다.", ...
            referenceNames(i));
    end

    if any(~isfinite(values))
        error( ...
            "%s에 NaN 또는 Inf가 포함되어 있습니다.", ...
            referenceNames(i));
    end
end

%% 3. 상대 reference 시간을 절대 simulation time으로 이동
relativeTimeRef = rawTimeRef - rawTimeRef(1);
timeRef = segmentStartTime + relativeTimeRef;

%% 4. 필요 시 yaw의 2*pi branch를 실제 yaw 근처로 정렬
% Candidate 내부 yaw는 이미 unwrap되어 있으므로 형상은 바꾸지 않고,
% 전체 벡터에 동일한 2*pi 배수만 더한다.
if isfinite(yawAnchor)
    turnOffset = round((yawAnchor - yawRef(1)) / (2*pi));
    yawRef = yawRef + turnOffset * 2*pi;
elseif ~isnan(yawAnchor)
    error("yawAnchor는 유한한 scalar 또는 NaN이어야 합니다.");
end

%% 5. Reference path curvature 계산
dxPath = diff(xRef);
dyPath = diff(yRef);
dsPath = hypot(dxPath, dyPath);

if any(dsPath <= 1e-6)
    error( ...
        "Reference 경로에 서로 지나치게 가까운 중복 점이 있습니다.");
end

sPath = [0; cumsum(dsPath)];
curvatureRef = gradient(yawRef, sPath);
curvatureRef = curvatureRef(:);

if any(~isfinite(curvatureRef))
    error("curvatureRef에 NaN 또는 Inf가 포함되어 있습니다.");
end

%% 6. From Workspace용 timeseries 생성
egoXRefTS = timeseries(xRef, timeRef);
egoXRefTS.Name = 'egoXRef';

egoYRefTS = timeseries(yRef, timeRef);
egoYRefTS.Name = 'egoYRef';

egoYawRefTS = timeseries(yawRef, timeRef);
egoYawRefTS.Name = 'egoYawRef';

egoVRefTS = timeseries(vRef, timeRef);
egoVRefTS.Name = 'egoVRef';

egoReferenceTS = timeseries( ...
    [xRef, yRef, yawRef, vRef], ...
    timeRef);
egoReferenceTS.Name = 'egoReference';

egoCurvatureRefTS = timeseries(curvatureRef, timeRef);
egoCurvatureRefTS.Name = 'egoCurvatureRef';

%% 7. Supervisory scalar 준비
if isfield(simulinkCmd, "decisionValid")
    egoDecisionValid = logical(simulinkCmd.decisionValid);
elseif isfield(simulinkCmd, "valid")
    egoDecisionValid = logical(simulinkCmd.valid);
else
    egoDecisionValid = true;
end

egoActionCode = uint8(simulinkCmd.actionCode);
egoTargetD = double(simulinkCmd.targetD);
egoTargetV = double(simulinkCmd.targetV);

egoReferenceNumPoints = uint16(numRefPoints);
egoReferenceStartTime = double(timeRef(1));
egoReferenceStopTime = double(timeRef(end));

if isfield(simulinkCmd, "sampleTime")
    egoReferenceSampleTime = double(simulinkCmd.sampleTime);
else
    egoReferenceSampleTime = double(relativeTimeRef(2) - relativeTimeRef(1));
end

if ~isscalar(egoReferenceSampleTime) || ...
        ~isfinite(egoReferenceSampleTime) || ...
        egoReferenceSampleTime <= 0
    error("egoReferenceSampleTime은 양의 유한한 scalar여야 합니다.");
end

%% 8. 출력 구조체
referenceInput.simulinkCmd = simulinkCmd;

referenceInput.egoXRefTS = egoXRefTS;
referenceInput.egoYRefTS = egoYRefTS;
referenceInput.egoYawRefTS = egoYawRefTS;
referenceInput.egoVRefTS = egoVRefTS;
referenceInput.egoReferenceTS = egoReferenceTS;
referenceInput.egoCurvatureRefTS = egoCurvatureRefTS;

referenceInput.egoDecisionValid = egoDecisionValid;
referenceInput.egoActionCode = egoActionCode;
referenceInput.egoTargetD = egoTargetD;
referenceInput.egoTargetV = egoTargetV;

referenceInput.egoReferenceSampleTime = egoReferenceSampleTime;
referenceInput.egoReferenceNumPoints = egoReferenceNumPoints;
referenceInput.egoReferenceStartTime = egoReferenceStartTime;
referenceInput.egoReferenceStopTime = egoReferenceStopTime;

% 진단 및 테스트용 raw numeric data
referenceInput.relativeTimeRef = relativeTimeRef;
referenceInput.timeRef = timeRef;
referenceInput.xRef = xRef;
referenceInput.yRef = yRef;
referenceInput.yawRef = yawRef;
referenceInput.vRef = vRef;
referenceInput.curvatureRef = curvatureRef;

end
