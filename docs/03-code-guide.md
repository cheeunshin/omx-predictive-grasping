# 코드 읽는 순서

최종 실물 실행의 시작점은 [`robot/omx_three_color_sequence.py`](../robot/omx_three_color_sequence.py)입니다. `archive/development`의 코드는 이전 단계 기록이며 최종 폴더에 덮어쓰지 않습니다.

## 호스트에서 전체 순서를 읽기

| 파일 | 핵심 객체·함수 | 읽을 내용 |
|---|---|---|
| `omx_three_color_sequence.py` | `Sequence`, `main` | 최초 관측, P 입력, 색상 전환, 카메라 닫기·다시 열기, 요청·완료 확인 |
| `omx_sequence_tracking.py` | `Reacquire`, `RemovalGuard`, `verify_completion` | 새 관측으로 위상·속도 갱신, 이전 색상 제거, ID 대조 |
| `omx_sequence_overlay.py` | `pixel`, `annotate` | 원판 XY → 화면 표시, 예측 십자 |
| `omx_fast_color_camera.py` | `circle_model`, `run_robot` | 모델 요청과 Docker 프로세스 연결 |
| `omx_rgb_disk100.py` | `detect`, `table_homography`, `open_camera` | 색상 검출·좌표 변환·GStreamer 취득 |
| `omx_predict_preview.py` | `CircleTracker`, `Tracker` | 원 기하, 각도 회귀, 개발용 XY 예측 미리보기 |

`Tracker`의 XY 기반 네 예측 미리보기는 MATLAB 각도 기반 비교와 설정이 다릅니다. 이후 카메라 관측을 참조하는 미리보기 점수도 독립 위치 정답에 대한 실물 예측 RMSE와 다릅니다.

## 제어에서 한 색상 동작 읽기

| 파일 | 핵심 객체·함수 | 읽을 내용 |
|---|---|---|
| `omx_sequence_robot.py` | `solve_plan`, `move_with_stage_tolerance`, `main` | 시간·위치 동시 계획, 하강 한정 허용값, 실행·완료 기록 |
| `omx_workspace_pregrasp.py` | `SAMPLES`, `interpolated`, `goals` | 9개 기준점·삼각형 보간·접근/파지 자세 |
| `omx_disk_geometry.py` | `angles`, `position`, `ik_candidates` | raw 변환, 정기구학·역기구학 |
| `omx_right_down_onego.py` | `load_control`, `make_robot` | 내장 기존 제어 소스 로드, 상태 읽기·이동 |
| `omx_gripper_once.py` | `Gripper` | 단일 닫힘, 위치·전류 판정, 유지 |
| `omx_fast_carry.py` | `run_after_grasp`, `release_once`, `ready_for_next` | 상승·통 이동·열림·복귀 |
| `omx_carry_to_red.py` | `lift_goal`, `wait_arm_still` | 공용 상승·정지 확인; 별도 단일 시험 진입점도 있음 |
| `omx_host_watch.py` | `HostWatch` | 호스트 생존 확인 |
| `omx_fast_color_robot.py` | `solve_plan`, `main` | 단일 색상 단계의 별도 실행 경로 |
| `omx_empty_bin_return.py` | `identify`, `main` | 빈 그리퍼 복귀 시험 |

`omx_right_down_onego.py`는 큰 `CONTROL_SOURCE` 문자열을 실행해 기존 제어 객체를 구성하는 원본 구조를 유지했습니다. 해당 문자열 내부 함수는 일반적인 파일 최상위 함수 목록에 전부 드러나지 않습니다. 새 모듈로 분리하는 리팩터링은 이 자료 정리 작업에 포함하지 않았습니다.

## MATLAB 읽기

| 파일 | 역할 |
|---|---|
| `omx_predict_core.m` | 공통 설정, 가상 관측·지연 큐, 회귀·필터, 미래시각 오차 계산 |
| `omx_turntable_demo.m` | 시각화와 대화형 예측 |
| `omx_run_batch.m` | 세션 실행·CSV/MAT 저장·요약 |
| `omx_batch_config.m` | 배치 프리셋 |
| `omx_run_comparison.m` | 속도×예측 시간과 개별 요인 비교 구성·그림 생성 |
| `omx_comparison_config.m` | pilot/standard 조건과 난수 시드 |
| `omx_selftest.m` | 엔진 자체 점검 |
| `omx_batch_selftest.m` | 배치 출력 점검 |
| `omx_comparison_selftest.m` | 비교 계획·결과 점검 |

MATLAB 원본 사용 문서 세 개도 `simulation/matlab`에 보존했습니다. 함수별 정의 위치와 소스 링크는 [전체 함수 목록](api-reference.md)에 있습니다.
