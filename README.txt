작업 16: 2-cycle closed-loop replanning 통합시험

복사 위치:
- run_step16_test_two_cycle_replanning.m
  -> SMYD_TeamA 프로젝트 루트
- src/interface/extractEgoFeedbackFromSimulation.m
  -> SMYD_TeamA/src/interface/
- src/race/updateEgoFromSimulinkFeedback.m
  -> SMYD_TeamA/src/race/

실행:
project_startup
run_step16_test_two_cycle_replanning

필수 기존 파일:
- src/decision/plannerStep.m
- src/interface/buildSimulinkReferenceInput.m
- src/interface/applySimulinkReferenceInput.m
- data/results/Monza_cost_decision_v2.mat
- data/simulink_inputs/Monza_ego_simulink_input_v2.mat

필수 To Workspace 로그:
- xRefLog, yRefLog, vRefLog
- xEgoLog, yEgoLog, yawEgoRadLog, vEgoLog
