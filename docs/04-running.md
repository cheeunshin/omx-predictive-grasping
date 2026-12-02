# 설치·실행·재현

## A. 장비 없이 저장 결과 확인

저장소 루트에서 Python 3으로 실행합니다. 이 검증기는 표준 라이브러리만 사용하며 카메라·모터에 접근하지 않습니다.

```bash
python3 tools/verify_results.py
```

원본 CSV의 미완료 세션을 확인하고 재실행 결과를 합친 뒤 중복 없는 1,400개 완료 결과를 검증합니다. 주 실험 RMSE, sequence ID·request ID·색상 대응, 마지막 실행 시간과 접촉 후보·상승 전환 시간을 다시 계산합니다.

## B. MATLAB 시뮬레이션

실행 당시의 MATLAB 정확한 릴리스 번호는 확보 자료에 없습니다. 코드가 사용하는 `uifigure`, `uitable`, `RandStream`, `table` 등을 지원하는 MATLAB이 필요합니다. 전용 추적 도구상자 객체를 호출하지 않고 수치 구현합니다.

MATLAB 현재 폴더를 `simulation/matlab`으로 설정합니다.

```matlab
omx_selftest
omx_batch_selftest
omx_comparison_selftest
omx_turntable_demo
```

새 실험 결과를 생성하려면 다음을 실행합니다. 출력은 현재 폴더 하위의 새 실행 폴더이며 보존 결과를 덮어쓰지 않습니다.

```matlab
report = omx_run_comparison('pilot');
% standard는 더 큰 조건표이며 기존 보고서의 완료 실험이 아닙니다.
% report = omx_run_comparison('standard');
```

원본 pilot 결과에는 관측 기간 경계 문제로 중단된 20개 세션이 있습니다. 보존한 `retry20_...` 결과를 같은 전역 세션·방법 키로 대체하면 350개 세션이 완성됩니다. [결과 문서](05-results.md)를 참고합니다.

## C. Jetson과 실물 로봇

### 환경

| 위치 | 준비 |
|---|---|
| 호스트 | Python 3, NumPy, OpenCV, 카메라용 GStreamer 지원, Docker 명령 |
| 컨테이너 | 실행 중인 `open_manipulator`, Python 3, DYNAMIXEL SDK, 직렬 포트 접근 |
| 장비 | OMX-F, OpenRB-150, 카메라, 같은 관측 자세와 실험 배치 |
| 설정 | 해당 조명의 HSV JSON, 실제 모터 모드·한계·오류 상태 |

포맷 전 점검에서 Ubuntu 22.04.5, aarch64, L4T R36.4.7과 `robotis/open-manipulator:5.1.4` 기반 컨테이너를 확인했습니다. 변경된 컨테이너는 `omx-backup:preformat`으로 저장해 Windows에 별도 백업했습니다. 백업 이미지 자체와 Dockerfile은 GitHub에 없으며 호스트 pip·OpenCV 빌드의 완전한 버전 고정도 남아 있습니다. [백업·복원 안내](08-backup-restore.md)를 함께 확인합니다. 원본 제어 실행은 `/tmp/omx_check_sdk`를 `PYTHONPATH`에 추가합니다. 이 경로 또는 컨테이너 Python 환경에서 `dynamixel_sdk`가 실제로 import 가능한지 확인해야 합니다.

### HSV와 보정

실제 `Downloads/omx_rgb_hsv.json`의 존재를 확인하고 `host_project.tar.gz`에 상위 폴더를 백업했습니다. 해당 파일의 개별 내용은 아직 제출받지 못했으므로 GitHub에는 실측 설정으로 추가하지 않았습니다. 코드의 `DEFAULT`에서 만든 [`config/omx_rgb_hsv.example.json`](../config/omx_rgb_hsv.example.json)은 초기 예제이며 성공 당시 설정으로 표시하지 않습니다. `omx_rgb_disk100.py`의 조절 화면에서 실제 조명에 맞게 설정하고 저장합니다.

```bash
cd robot
/usr/bin/python3 omx_rgb_disk100.py --backend gst --config ../config/omx_rgb_hsv.json --table-xy
```

관측 자세·원판 배치·스펀지 표시 높이가 바뀌면 `CALIBRATION_UV`와 대응 실제 좌표를 새로 측정합니다. 단순히 예제 JSON을 복사하는 것으로 이 보정이 끝나는 것은 아닙니다.

### 원본 준비 순서

관측 자세와 열린 빈 그리퍼에서 시작합니다. 모터 오류와 이동 경로를 확인하고 Wizard의 통신 연결을 해제합니다. 아래 복사는 원본 README의 최종 통합 제어 파일 목록입니다.

```bash
cd robot
for f in omx_sequence_robot.py omx_fast_carry.py omx_carry_to_red.py omx_gripper_once.py omx_host_watch.py omx_workspace_pregrasp.py omx_right_down_onego.py omx_disk_geometry.py; do
    docker cp "$f" open_manipulator:/tmp/
done
```

카메라 관측과 요청 저장만 확인하려면 `--run` 없이 실행합니다. 카메라·GUI·설정 파일은 이 경우에도 필요합니다.

```bash
/usr/bin/python3 omx_three_color_sequence.py --config ../config/omx_rgb_hsv.json
```

검증된 배치에서 실제 순서를 실행하는 원본 명령은 다음과 같습니다.

```bash
/usr/bin/python3 omx_three_color_sequence.py --config ../config/omx_rgb_hsv.json --run
```

약 40초 최초 관측 후 준비 상태에서 영상 창의 P를 한 번 누릅니다. 빨강 → 파랑 → 초록이 끝나면 `sequence_complete`를 확인합니다. 프로그램 종료 후에도 모터 토크는 유지될 수 있으며 원본 안내의 장비 종료 절차를 따릅니다. 이 저장소 정리 환경에서는 모터 실행을 수행하지 않았습니다.

### 로그

호스트의 전체 순서 JSONL과 컨테이너의 색상별 상세 JSONL·요청·완료 JSON을 함께 보존합니다. 파일명만 맞추는 것보다 sequence ID와 request ID의 대응을 확인해야 합니다. 예시는 `results/robot/last-success`에 있습니다.

## D. GitHub Pages

저장소 루트의 `index.html`은 CSS와 설명을 포함한 정적 웹 문서입니다. 별도 빌드 서버 없이 열 수 있고, 사진·결과·코드 다운로드는 상대 경로로 연결됩니다.

1. 저장소에 전체 파일을 올립니다.
2. GitHub 저장소의 Settings → Pages → Source에서 GitHub Actions를 선택합니다.
3. Actions에서 `Publish project documentation` 워크플로를 수동 실행합니다.
4. 성공한 배포가 제공하는 실제 URL로 접속을 확인합니다.

설명 문서를 수정한 뒤 `python3 tools/build_site.py`로 웹 페이지를 다시 생성할 수 있습니다. 별도 Python 패키지가 필요하지 않습니다.

워크플로는 수동 실행으로만 시작합니다. 이 문서가 있다는 것만으로 Pages가 배포되었다는 뜻은 아닙니다. 원본 MATLAB 결과 전체를 내려받을 수 있도록 사이트 배포 파일에도 포함하며, 개발용 이전 ZIP은 웹 배포에서 제외합니다.
