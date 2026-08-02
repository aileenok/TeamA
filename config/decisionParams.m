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
params.trackMargin = 0.50;         % [m] 기존 center-point track 검사 여유
params.laneChangeD = 3.0;          % [m] 기본 lateral 추월 이동량
params.returnD = 0.0;              % [m] 현재 기준 라인(centerline)
params.returnLineTolerance = 0.80; % [m] 기준 라인 근처 판정

%% 3. Speed action
params.minCandidateSpeed = 25.0;   % [m/s]
params.maxCandidateSpeed = 83.3;   % [m/s]
params.overtakeSpeedGain = 6.0;    % [m/s]
params.maintainSpeedMargin = 1.0;  % [m/s] critical 상황에서 lead보다 느리게 설정

%% 4. MAINTAIN_LINE / TTC
params.followGap = 120.0;          % [m]
params.safeGap = 60.0;             % [m]
params.ttcCaution = 10.0;          % [s]
params.ttcCritical = 5.0;          % [s]

%% 5. Lead / corner look-ahead
params.leadLookAheadDistance = 300.0;    % [m]
params.cornerLookaheadDistance = 150.0;  % [m]
params.curvatureThreshold = 2.0e-4;      % [1/m]

%% 6. 기존 candidate hard collision / warning 검사
% vehicle.length = 5.5 m, vehicle.width = 1.9 m 가정 시
% hard longitudinal envelope ~= 5.5 + 1.0 = 6.5 m
% hard lateral envelope      ~= 1.9 + 0.3 = 2.2 m
params.collisionSBuffer = 6.50;    % [m]
params.collisionDBuffer = 2.20;    % [m]

% warning 영역은 invalid가 아니라 safety cost에 반영
params.warningSBuffer = 30.0;      % [m]
params.warningDBuffer = 3.0;       % [m]

%% 7. 추가 hard constraint 설정

% 차량 body와 track boundary 사이 최소 여유
params.hardOfftrackBuffer = 0.20;    % [m]

% Candidate trajectory는 수치 미분으로 dynamics를 추정하므로
% 한계 대비 10%의 수치 여유를 허용한다.
params.hardDynamicTolerance = 1.10;  % [-]

% 가속도/마찰/조향 한계 초과 candidate를 hard invalid 처리한다.
params.enableDynamicHardConstraint = true;

% 실제 Simulink longitudinal controller가 안정적으로 추종할 수 있는
% planning 단계의 보수적 감속도
params.planningDecel = 3.5;  % [m/s^2]

%% 8. Soft safety cost 설정

params.costTauSafety = 1.5;                  % [s]
params.costMinLongitudinalWarning = 5.0;    % [m]
params.costLateralWarningExtra = 0.8;       % [m]

params.costTTCWarning = 5.0;                 % [s]
params.costTTCCritical = 2.0;                % [s]

params.costDesiredTrackMargin = 1.0;         % [m]

%% 9. Dynamic cost 설정

% utilization 70%부터 soft penalty 증가 >> 원래 70%로 설정했었는데 70%까지 올라오는 애가 많이 없음... dynamic cost의 존재 이유를 재고해야할 수도..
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

% actual yaw/slip state는 아직 없으므로 현재 비활성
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
