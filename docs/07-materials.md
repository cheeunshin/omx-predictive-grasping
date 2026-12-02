# 자료 현황과 출처

## 이번 정리에 확보한 자료

| 자료 | 저장 위치 | 상태 |
|---|---|---|
| `OMX_MATLAB_v3.zip` | `simulation/matlab`, `results/simulation` | 코드·원본 실험 결과 전개 |
| 최종 복원 통합 ZIP | `robot`, `archive/development` | 원본 파일명과 바이트 유지 |
| 이전 단계 코드·ZIP | `archive/development` | 최종 폴더와 분리 보존 |
| `sequence.jsonl` | `results/robot/last-success` | 마지막 성공 전체 순서 |
| `three_color_details.tar.gz` | `results/robot/last-success` | 세 색상 9개 파일로 전개 |
| 최신 최종보고서 | `docs/report.md` | 문단·표·포함 이미지를 웹 문서로 전환 |
| 11/29 상세 보고서·AtoZ 안내 | `docs/history` | 이전 문서 전환본 |
| 최신 보고서의 사진·그래프 9개 | `docs/assets` | 포함 이미지 추출 |

최신 보고서는 2026-12-02 수정본을 읽었습니다. 공개용 전환 문서에는 학번을 넣지 않았습니다. 보고서 원본의 미삽입 그림·영상 자리표시는 전환본에도 미확보 상태로 표시합니다. 아직 없는 그림을 생성된 실험 증거처럼 채우지 않았습니다.

## 아직 확보되지 않은 항목

| 항목 | 현재 영향 |
|---|---|
| 성공 당시 별도 `omx_rgb_hsv.json` | 코드 기본값 예제만 제공; 재현 시 현장 HSV 조정 필요 |
| 원본 시연 영상 | 재생 영상·링크를 추가하지 못함 |
| 보고서의 미삽입 자세·파지·완료 사진 | 해당 장면을 증명하는 갤러리는 미완성 |
| 컨테이너 이미지·Dockerfile | 같은 실행 환경을 바로 복제할 수 없음 |
| OS·MATLAB·라이브러리 정확한 버전 기록 | 버전 고정 재현은 불완전 |
| 실패를 포함한 전체 실물 반복 로그 | 실제 전체 성공률 계산 불가 |

## 원본 자료와 정리 작업

실행 소스는 이름을 유지해 배치했습니다. 설명 문서·결과 검증기·정적 웹 페이지·Pages 워크플로는 이번 정리에서 추가했습니다. `tools/source-files.json`은 저장한 원본 코드·결과·이미지·이전 패키지의 SHA-256 목록입니다.

MATLAB과 장비는 이 작업 환경에 없어 새 시뮬레이션·로봇 실험을 실행하지 않았습니다. Python 문법, 기존 카메라 없는 자체 점검, 저장 결과·로그·문서 링크를 확인합니다. 실제 확인 결과는 `docs/validation.md`에 기록합니다.

## 참고문헌

다음은 최신 보고서에 기록된 공식 참고자료입니다. 이 저장소의 근거 수치는 확보한 코드·CSV·로그에서 확인했습니다. 아래 문서의 내용이나 최신 버전을 이번 정리에서 다시 조사한 것은 아닙니다.

- [OpenCV: inRange](https://docs.opencv.org/4.x/da/d97/tutorial_threshold_inRange.html)
- [OpenCV: Camera Calibration and 3D Reconstruction](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)
- [MathWorks: trackingABF](https://www.mathworks.com/help/radar/ref/trackingabf.html)
- [MathWorks: trackingKF](https://www.mathworks.com/help/driving/ref/trackingkf.html)
- [ROBOTIS: OMX Hardware Specification](https://docs.robotis.com/docs/systems/omx/specifications/hardware/)
- [ROBOTIS: XL330-M288-T](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/)
