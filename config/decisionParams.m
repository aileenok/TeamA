function params = decisionParams()
% decisionParams
% Candidate action 생성, 충돌/트랙 검사, cost-based decision에 사용하는 설정값
%
% 중요:
%   기존 프로젝트의 flat field 구조를 그대로 유지한다.
%   decision.action.xxx / decision.cost.xxx 같은 중첩 구조는 사용하지 않는다.

%% 1. Candidate trajectory 생성

params.dt = 0.10;                  % [s] candidate sampling interval
params.horizon = 3.0;              % [s] prediction horizon

% 3초 horizon 끝에 도달하는 것보다,
% 약 2.5초에 목표값에 도달하고 마지막 0.5초 동안 유지하도록 설정
params.laneChangeTime = 2.5;       % [s]
params.speedTransitionTime = 2.5;  % [s]

%% 2. Track / lateral action

% candidate center가 boundary로부터 확보해야 하는 최소 여유
% 현재 vehicle 기준:
% vehicle.width/2 + hardOfftrackBuffer = 0.95 + 0.20 = 1.15 m
params.trackMargin = 1.15;         % [m]

params.laneChangeD = 3.0;          % [m] 기본 lateral 추월 이동량
params.returnD = 0.0;              % [m] 기준 라인(centerline)

% RETURN_TO_LINE 완료 판정
% 위치만 보고 복귀 완료로 판단하면 차량이 아직 횡방향으로 움직이는 중에도
% RETURN이 종료될 수 있으므로 heading 조건을 함께 사용한다.
params.returnLineTolerance = 0.30;           % [m]
params.returnHeadingTolerance = deg2rad(3.0); % [rad]

%% 3. Speed action

params.minCandidateSpeed = 25.0;   % [m/s]
params.maxCandidateSpeed = 83.3;   % [m/s]
params.overtakeSpeedGain = 6.0;    % [m/s]
params.maintainSpeedMargin = 1.0;  % [m/s] critical 상황에서 lead보다 느리게 설정

% 0808
params.safetyMinSpeed = 1.0;   % [m/s] dynamic safety planning용 수치 floor

%% 4. MAINTAIN_LINE / TTC

params.followGap = 120.0;          % [m]
params.safeGap = 60.0;             % [m]
params.ttcCaution = 10.0;          % [s]
params.ttcCritical = 5.0;          % [s]

%% 5. Lead / corner look-ahead

% 앞차 검색 거리
params.leadLookAheadDistance = 300.0;  % [m]

% 곡률 기반 속도 계획에서 사용하는 최소 look-ahead 거리
% 고속에서는 dynamic look-ahead 계산에 의해 이보다 길어진다.
params.cornerLookaheadDistance = 300.0;  % [m]

% 이 값보다 작은 곡률은 사실상 직선으로 취급
params.curvatureThreshold = 2.0e-4;  % [1/m]

% Dynamic curvature look-ahead 설정
%
% targetSpeed는 차량이 반드시 이 속도로 주행한다는 뜻이 아니다.
% 현재 또는 계획 속도에서 이 속도까지 감속하는 데 필요한 거리를
% 계산하기 위한 보수적인 기준 속도다.
params.curvatureLookaheadTargetSpeed = 30.0;  % [m/s]

% 재계획과 제어 응답 동안 이동하는 거리를 고려
params.curvatureLookaheadReactionTime = 1.0;  % [s]

% 모델 오차, 제어 추종 오차, 곡률 변화에 대한 추가 거리
params.curvatureLookaheadBuffer = 150.0;      % [m]

%% 6. Collision / warning / return gating

% vehicle.length = 5.5 m, vehicle.width = 1.9 m 가정 시
% hard longitudinal envelope ~= 5.5 + 1.0 = 6.5 m
% hard lateral envelope      ~= 1.9 + 0.3 = 2.2 m
params.collisionSBuffer = 6.50;    % [m]
params.collisionDBuffer = 2.20;    % [m]

% 추월 완료 후 복귀 판단용 rear vehicle 설정
params.rearLookBehindDistance = 80.0;  % [m]

% 바로 뒤 차량과 이 거리 이상 확보한 뒤 복귀 허용
params.returnMinRearGap = 15.0;        % [m]

% return line 주변에 있는 뒤차만 복귀를 방해한다고 판단
params.returnCorridorHalfWidth = ...
    params.collisionDBuffer + 0.5;     % [m]

% warning 영역은 invalid가 아니라 safety cost에 반영
params.warningSBuffer = 30.0;      % [m]
params.warningDBuffer = 3.0;       % [m]

%% 7. 추가 hard constraint / speed planning

% 차량 body와 track boundary 사이 최소 여유
params.hardOfftrackBuffer = 0.20;  % [m]

% Candidate trajectory는 수치 미분으로 dynamics를 추정하므로
% 한계 대비 10%의 수치 여유를 허용한다.
params.hardDynamicTolerance = 1.10;  % [-]

% 가속도/마찰/조향 한계 초과 candidate를 hard invalid 처리한다.
params.enableDynamicHardConstraint = true;

% Backward speed envelope 계산용 보수적 감속도.
% 작은 값을 사용하면 미래 코너 제한 속도가 더 앞쪽까지 전파되어
% 코너 감속을 더 일찍 시작한다.
params.envelopeDecel = 2.5;        % [m/s^2]

% 정상 candidate speed profile의 계획 감속도
params.planningDecel = 3.5;        % [m/s^2]

% Envelope보다 빠른 상태를 복구할 때 허용하는 최대 계획 감속도
params.recoveryDecel = 4.5;        % [m/s^2]

% 속도 초과분을 추가 감속도로 변환
params.catchUpGain = 0.7;          % [1/s]

% Simulink 속도 추종 오차를 고려한 envelope 여유
params.speedTrackingMargin = 1.0;  % [m/s]

%% 8. Soft safety cost 설정

params.costTauSafety = 1.5;                  % [s]
params.costMinLongitudinalWarning = 5.0;    % [m]
params.costLateralWarningExtra = 0.8;       % [m]
params.costTTCWarning = 5.0;                % [s]
params.costTTCCritical = 2.0;               % [s]
params.costDesiredTrackMargin = 1.0;        % [m]

%% 9. Dynamic cost 설정

% utilization 70%부터 soft penalty 증가
% utilization 110% 초과 시 hard invalid
params.costDynamicSoftStart = 0.70;

%% 10. Race advantage cost 설정

params.costTimeTargetDistance = 150.0;      % [m]
params.costFutureLookAheadTime = 1.0;       % [s]

%% 11. Safety cost 내부 가중치 (합 = 1)

params.wCollision = 0.35;
params.wOfftrack = 0.05;
params.wClearance = 0.20;
params.wTTC = 0.20;
params.wTrackMargin = 0.20;

%% 12. Dynamic cost 내부 가중치 (합 = 1)

params.wFriction = 0.40;
params.wLateralAccel = 0.25;
params.wLongitudinal = 0.20;
params.wSteering = 0.15;

% actual yaw/slip state는 아직 cost에 직접 사용하지 않으므로 비활성
params.wYaw = 0.0;
params.wSlip = 0.0;

%% 13. Race advantage cost 내부 가중치 (합 = 1)

params.wTime = 0.15;
params.wProgress = 0.40;
params.wExitSpeed = 0.20;
params.wFutureProgress = 0.15;
params.wRecovery = 0.10;

%% 14. 최상위 cost 가중치

params.lambdaSafety = 0.35;
params.lambdaDynamic = 0.25;
params.lambdaRace = 0.40;

%% 15. Invalid / tie-break

params.costInvalidPenalty = 1.0e6;
params.costTieRelativeTolerance = 0.05;  % 5%

end
