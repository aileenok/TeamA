function vehicle = vehicleParams(mode)
% vehicleParams
% SMYD_TeamA 차량 형상 및 주행 성능 파라미터
%
% 입력:
%   mode = "conservative" 또는 "race"
%
% 출력:
%   vehicle 구조체
%
% 주요 convention:
%   속도          [m/s]
%   가속도        [m/s^2]
%   길이          [m]
%   각도          [rad]
%   중력가속도    [m/s^2]

arguments
    mode string = "race"
end

%% 1. 공통 차량 형상 및 물리 상수

vehicle.g = 9.81;          % 중력가속도 [m/s^2]

vehicle.length = 5.50;     % 차량 전체 길이 [m]
vehicle.width = 1.90;      % 차량 전체 폭 [m]
vehicle.wheelbase = 2.80;  % 축거 [m]

%% 2. 주행 모드별 성능 파라미터

switch lower(mode)

    case "conservative"

        vehicle.name = "Conservative baseline vehicle";

        vehicle.maxSteer = deg2rad(20);  % 최대 조향각 [rad]

        vehicle.minSpeed = 0.0;          % 최소 속도 [m/s]
        vehicle.maxSpeed = 60.0;         % 최대 속도 [m/s]

        vehicle.maxAccel = 4.0;          % 최대 가속도 [m/s^2]
        vehicle.maxDecel = 8.0;          % 최대 감속도 크기 [m/s^2]

        vehicle.mu = 1.20;                % 타이어-노면 마찰계수 [-]

    case "race"

        vehicle.name = "Race car assumption";

        vehicle.maxSteer = deg2rad(20);  % 최대 조향각 [rad]

        vehicle.minSpeed = 0.0;          % 최소 속도 [m/s]
        vehicle.maxSpeed = 83.3;         % 약 300 km/h

        vehicle.maxAccel = 8.0;          % 최대 가속도 [m/s^2]
        vehicle.maxDecel = 14.0;         % 최대 감속도 크기 [m/s^2]

        vehicle.mu = 1.60;                % 레이싱 타이어 가정 [-]

    otherwise

        error( ...
            "지원하지 않는 vehicle mode입니다: %s", ...
            mode);
end

%% 3. 파생 파라미터

% 단순 마찰 원 기반 최대 횡가속도
vehicle.maxLateralAccel = vehicle.mu * vehicle.g;

% 현재는 차량 무게중심이 wheelbase 중앙에 있다고 단순 가정
vehicle.cgToFront = vehicle.wheelbase / 2;
vehicle.cgToRear = vehicle.wheelbase / 2;

% 표시 및 로그용 속도
vehicle.maxSpeedKph = vehicle.maxSpeed * 3.6;

%% 4. Simulink Vehicle Body 3DOF용 초기 동역학 파라미터
% 현재 값들은 첫 Simulink 배선 및 폐루프 검증용 초기값이다.
% 실제 레이싱카 데이터 확보 후 조정할 수 있다.

vehicle.mass = 1575.0;                    % [kg]
vehicle.cgHeight = 0.35;                  % [m]
vehicle.yawInertia = 4000.0;              % [kg*m^2]

vehicle.cornerStiffnessFront = 19000.0;  % [N/rad]
vehicle.cornerStiffnessRear = 19000.0;   % [N/rad]

vehicle.frontalArea = 2.0;               % [m^2]
vehicle.dragCoefficient = 0.30;          % [-]

end