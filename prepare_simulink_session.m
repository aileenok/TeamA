function prepare_simulink_session()
% prepare_simulink_session
% race_simulation.slx 실행에 필요한 Base Workspace 변수를 준비한다.

%% 1. 프로젝트 경로 설정
project_startup;

%% 2. 차량 파라미터 생성
vehicle = vehicleParams("race");

requiredVehicleFields = [
    "mass"
    "cgToFront"
    "cgToRear"
    "cgHeight"
    "cornerStiffnessFront"
    "cornerStiffnessRear"
    "yawInertia"
    "frontalArea"
    "dragCoefficient"
    "g"
    "mu"
    "maxSteer"
];

missingFields = requiredVehicleFields( ...
    ~isfield(vehicle, requiredVehicleFields));

if ~isempty(missingFields)
    error( ...
        "vehicleParams에 필요한 필드가 없습니다: %s", ...
        strjoin(missingFields, ", "));
end

%% 3. Simulink reference 입력 파일 로드
inputFile = fullfile( ...
    "data", ...
    "simulink_inputs", ...
    "Monza_ego_simulink_input_v2.mat");

if ~isfile(inputFile)
    error( ...
        "Simulink 입력 파일을 찾을 수 없습니다: %s\n" + ...
        "먼저 run_step10_prepare_simulink_input을 실행하세요.", ...
        inputFile);
end

inputData = load(inputFile);

requiredInputFields = [
    "egoXRefTS"
    "egoYRefTS"
    "egoYawRefTS"
    "egoVRefTS"
    "egoCurvatureRefTS"
];

missingInputFields = requiredInputFields( ...
    ~isfield(inputData, requiredInputFields));

if ~isempty(missingInputFields)
    error( ...
        "Simulink 입력 MAT 파일에 필요한 변수가 없습니다: %s", ...
        strjoin(missingInputFields, ", "));
end

%% 4. Reference 입력을 Base Workspace에 등록
inputNames = fieldnames(inputData);

for i = 1:numel(inputNames)
    assignin( ...
        "base", ...
        inputNames{i}, ...
        inputData.(inputNames{i}));
end

%% 5. 초기 상태 계산
egoX0Project = double(inputData.egoXRefTS.Data(1));
egoY0Project = double(inputData.egoYRefTS.Data(1));
egoYaw0Project = double(inputData.egoYawRefTS.Data(1));
egoV0 = double(inputData.egoVRefTS.Data(1));

egoX0Body = egoX0Project;
egoY0Body = -egoY0Project;
egoYaw0Body = -egoYaw0Project;

%% 6. 차량·초기조건을 Base Workspace에 등록
assignin("base", "vehicle", vehicle);

assignin("base", "egoX0Project", egoX0Project);
assignin("base", "egoY0Project", egoY0Project);
assignin("base", "egoYaw0Project", egoYaw0Project);

assignin("base", "egoX0Body", egoX0Body);
assignin("base", "egoY0Body", egoY0Body);
assignin("base", "egoYaw0Body", egoYaw0Body);
assignin("base", "egoV0", egoV0);

fprintf("\n=== Simulink Session Prepared ===\n");
fprintf("Vehicle mass : %.1f kg\n", vehicle.mass);
fprintf("Initial speed: %.3f m/s\n", egoV0);
fprintf("Initial yaw  : %.6f rad\n", egoYaw0Body);
fprintf("Input file   : %s\n", inputFile);

end