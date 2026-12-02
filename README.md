# 미래 위치 예측 기반 회전 물체 파지·색상 분류

**Robotic Grasping and Color Sorting of Rotating Objects Using Future Position Prediction**

회전판을 멈추지 않고 움직이는 물체의 미래 위치를 계산해 로봇팔로 집고, 빨강·파랑·초록 통으로 분류하는 한양대학교 전기공학 졸업작품입니다.

![HSV 기반 세 색상 검출](docs/assets/image5.png)

게시 현황과 미전송 원본 2개는 [업로드 상태](docs/upload-status.md)에 기록했습니다.

## 무엇을 해결했나

카메라가 본 위치로 팔을 보내는 동안에도 물체는 움직입니다. 관측 좌표를 그대로 목표로 사용하면 도착할 때 물체가 다른 곳에 있습니다. 이 프로젝트는 **예상 접촉 시각의 위치**를 구하고, 목표마다 다른 팔 이동 시간과 그리퍼 닫힘 시간을 함께 계산합니다.

MATLAB에서는 네 예측기의 오차를 비교했습니다. 실물에서는 영상 검출 → 좌표 변환 → 원 궤적 추정 → 각도 회귀 → 자세·시각 계획 → 파지·분류·복귀를 연결했습니다.

## 먼저 보기

| 알고 싶은 내용 | 문서 |
|---|---|
| 전체 시스템과 설계 이유 | [시스템 구성](docs/01-system.md) |
| 좌표 보정·예측·역기구학·시간 계획 | [구현 방법](docs/02-methods.md) |
| 어떤 코드부터 읽어야 하나 | [코드 안내](docs/03-code-guide.md) · [전체 함수 목록](docs/api-reference.md) |
| 설치와 실행 | [실행 가이드](docs/04-running.md) |
| 실험 수치와 원본 근거 | [결과와 해석](docs/05-results.md) |
| 시행착오와 이전 버전 | [개발 과정](docs/06-development.md) |
| 보고서 전체 내용 | [최신 보고서 전환본](docs/report.md) |
| 확보 자료와 아직 없는 자료 | [자료 현황](docs/07-materials.md) |
| 포맷 전 백업과 복원 | [백업·복원 안내](docs/08-backup-restore.md) |

웹사이트 형태의 설명은 [index.html](index.html)에 준비되어 있습니다. GitHub Pages를 활성화하면 같은 내용을 웹에서 읽을 수 있습니다. 배포 절차는 [실행 가이드](docs/04-running.md)에 있습니다.

## 확인한 결과

| 평가 | 결과 | 해석 범위 |
|---|---|---|
| 시뮬레이션 | 70개 조건 × 5개 시드 = 350개 세션, 1,400개 방법별 결과 | 알려진 원운동 기하에서의 위치 예측 |
| 일정 속도 주 실험 | 칼만필터 RMSE **2.161 mm** | 9개 속도·예측 시간 조건 × 5개 시드 통합 |
| 속도 변화 주 실험 | α–β 필터 RMSE **3.530 mm** | 위와 같은 집계 방식 |
| 실물 통합 동작 | 빨강 → 파랑 → 초록 파지·배출·관측 복귀 | 마지막 성공 실행의 로그와 보고서 관찰 기록 |
| 마지막 실행 소요 | 프로그램 시작부터 **208.46초**, P 확정부터 **164.55초** | 보존한 한 실행의 시간 |

![시뮬레이션 방법별 RMSE](docs/assets/image2.png)

시뮬레이션 RMSE는 실제 파지 성공률이 아닙니다. 실물 최종 예측은 **원 궤적 추정과 각도 회귀**를 사용하며, 네 예측기를 실물 파지 성능으로 비교한 결과는 없습니다. 보고서는 세 차례 정상 시연을 기록하지만 보존한 상세 성공 로그는 마지막 한 실행입니다.

## 장치와 소프트웨어

| 구분 | 구성 |
|---|---|
| 로봇 | ROBOTIS OMX-F, 팔 관절 ID 11~15, 그리퍼 ID 16 |
| 제어 컴퓨터·연결 | Jetson AGX Orin, OpenRB-150, USB 카메라 |
| 영상·계획 | Ubuntu 호스트, Python 3, OpenCV, NumPy, GStreamer |
| 모터 제어 | `open_manipulator` Docker 컨테이너, DYNAMIXEL SDK 직접 명령 |
| 통신 | `/dev/ttyACM0`, 1 Mbps, Protocol 2.0 |
| 사전 실험 | MATLAB 수치 구현, 전용 추적 도구상자 호출 없음 |

이전 대화의 OpenManipulator-X 명칭 대신, 최신 보고서와 코드가 사용하는 **OMX-F의 다섯 팔 관절 + 그리퍼 구성**을 기준으로 정리했습니다.

## 코드 구성

| 경로 | 내용 |
|---|---|
| `robot/` | 최종 복원 통합 패키지의 Python 소스 16개와 원본 안내문 |
| `simulation/matlab/` | MATLAB 예측 엔진·UI·배치 실험·기존 자체 점검 |
| `results/simulation/` | 원본 CSV, MAT, FIG, PNG와 재실행 결과 |
| `results/robot/last-success/` | 전체 순서 로그와 색상별 요청·상세·완료 기록 |
| `archive/development/` | 이전 단계 코드와 시험 패키지 |
| `docs/` | 설계·방법·코드·실행·결과·개발 기록 |
| `tools/verify_results.py` | 하드웨어 없이 CSV·로그의 수치를 재확인 |

## 빠른 시작: 장비 없이 결과 확인

표준 Python만으로 저장된 결과를 확인할 수 있습니다.

```bash
python3 tools/verify_results.py
```

MATLAB에서 `simulation/matlab`을 현재 폴더로 설정합니다.

```matlab
omx_selftest
omx_batch_selftest
omx_comparison_selftest
omx_turntable_demo
% 새 파일을 생성하며 전체 비교를 재실행할 때:
report = omx_run_comparison('pilot');
```

로봇 실행에는 실험 배치·모터 설정·HSV 설정·컨테이너 준비가 필요합니다. 자세한 순서는 [실행 가이드](docs/04-running.md)를 따릅니다. 실제 HSV 설정과 변경된 Docker 환경은 포맷 전 별도 백업을 생성해 Windows로 전송했고, 5개 파일의 SHA-256 일치를 확인했습니다. 실제 HSV JSON과 환경 아카이브 자체는 GitHub에 업로드되지 않았고 시연 영상도 미확보 상태이므로, 이 저장소만으로 전체 장비 재현이 완결되지는 않습니다. 자세한 보관 범위와 복원 순서는 [백업·복원 안내](docs/08-backup-restore.md)에 기록했습니다.

## 참여

| 참여자 | 수행 |
|---|---|
| 신채은 | MATLAB 시뮬레이션, 조건별 예측 성능 비교·분석 |
| 김채영 | Jetson·OMX-F 연결, 영상·좌표 보정, 자세 측정, 제어·실물 검증 |
| 공동 | 연구 목표·결과 정리, 보고서 취합·발표 |

학번은 웹 공개용 전환 문서에서 제외했습니다. 원래 소스와 실행 로그는 보존했으며, 이 정리 작업에서 로봇 시험이나 새 MATLAB 실험을 수행한 것은 아닙니다. 별도의 코드 재사용 라이선스는 아직 지정하지 않았습니다.
