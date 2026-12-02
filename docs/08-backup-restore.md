# 포맷 전 백업과 복원 안내

이 문서는 사용자가 젯슨과 Windows에서 직접 실행하고 공유한 터미널 결과를 근거로 2026-12-03에 추가했습니다. 백업의 생성·파일 구조 검사·Windows 전송 해시 일치를 확인했습니다. 새 장비에서의 복원 부팅이나 실제 로봇 실행은 아직 시험하지 않았습니다.

## 저장소와 별도 백업의 역할

| 대상 | 역할 | 보관 상태 |
|---|---|---|
| 이 GitHub 저장소 | 설명, 코드, MATLAB 결과, 보존 로그 | 공개 저장소 |
| `omx_backup` 폴더 | 실제 호스트 파일과 변경된 Docker 실행 환경 | 사용자 Windows PC에 별도 보관, GitHub에 미업로드 |
| 실제 HSV JSON | 성공 실험에 사용한 설정 | 호스트 백업에 포함되는 경로 확인; 개별 내용은 아직 저장소에 받지 않음 |

GitHub만으로 모든 환경이 복원된다는 뜻은 아닙니다. 두 자료를 함께 보관합니다. ARM64 Docker 백업을 일반 Windows/x86 PC에서 동일하게 실행할 수 있다고 가정하지 않습니다.

## 실제 확인한 환경

| 항목 | 확인값 |
|---|---|
| 계열 | Jetson AGX Orin 프로젝트, aarch64 |
| 운영체제 | Ubuntu 22.04.5 LTS |
| NVIDIA L4T | R36, revision 4.7 |
| JetPack 메타패키지 버전 | 아직 별도 확인하지 않음; L4T에서 추정해 적지 않음 |
| 실행 컨테이너 | `open_manipulator` |
| 기존 이미지 | `robotis/open-manipulator:5.1.4` |
| 기존 이미지 ID | `sha256:ca73ac355c556ea1007fe44176e8b93a3d6fc8f30e72ec78edccf335dbbd8200` |
| 백업 이미지 태그 | `omx-backup:preformat` |
| 백업 이미지 ID | `sha256:171d7d5cceda87620fd32d93600d6fe85d0c123cb25d4201cd5bd25574911608` |
| 젯슨 백업 위치 | `/mnt/t500/omx_backup` |
| 별도 사본 | Windows 사용자 다운로드 폴더의 `omx_backup` |
| 다른 프로젝트 | VLA·LeRobot 컨테이너는 이번 Docker 백업 대상에 포함하지 않음 |

정확한 Docker·호스트 패키지 버전 전체 출력은 별도 백업의 `system_info.txt`에 기록하도록 실행했습니다. 파일 내용 자체를 저장소에 제출받아 대조한 상태는 아닙니다. 호스트의 pip 설치 패키지와 OpenCV 빌드 옵션은 `dpkg-query`만으로 완전히 기록되지 않을 수 있어 별도 확인이 남아 있습니다.

## 백업에 포함한 실제 경로

호스트의 다음 두 폴더를 하나의 압축 파일에 저장했습니다.

- `/home/unicon/Downloads`
- `/home/unicon/open_manipulator`

확인한 주요 파일은 다음과 같습니다.

| 내용 | 원래 위치 |
|---|---|
| 최종 실행본 | `Downloads/omx_three_color_sequence_restored_test/omx_three_color_sequence.py` |
| 실제 색상 설정 | `Downloads/omx_rgb_hsv.json` |
| 성공 실행 자료 | `Downloads/omx_last_success_log` |
| 로봇 모델 | `open_manipulator/open_manipulator_description/urdf/omx_f/omx_f.urdf` |
| 컨테이너의 호스트 워크스페이스 | `open_manipulator/docker/workspace` |

Docker에는 위 호스트 경로를 연결하는 bind mount가 있었습니다. 이미지 스냅샷과 호스트 압축 파일을 함께 보관해야 합니다. 컨테이너 내부에서 확인한 `/tmp/omx*` 소스·SDK·로그는 별도의 `/tmp` 전체 마운트가 아닌 컨테이너 파일이었으며, 스냅샷 대상으로 삼았습니다. 아직 백업 이미지에서 해당 파일을 다시 꺼내 최종 실행본과 해시를 비교한 것은 아닙니다.

## Windows에 보관된 파일

| 파일 | 사용자 출력의 크기 | 내용 |
|---|---|---|
| `host_project.tar.gz` | 약 175MB | Downloads, open_manipulator |
| `docker_environment.tar` | 약 1.9GB | 변경사항을 반영해 commit한 이미지의 save 결과 |
| `container_settings.json` | 약 9.8KB | 원래 컨테이너 inspect 설정 |
| `host_device_rules.tar.gz` | 약 11KB | udev 규칙과 fstab |
| `system_info.txt` | 약 117KB | OS·커널·L4T·사용자/그룹·Docker·호스트 패키지 목록 |
| `SHA256SUMS.txt` | 438바이트 | 위 5개 파일의 SHA-256 |

`container_settings.json`은 별도 복원 자료입니다. 원문에는 환경변수와 호스트 경로가 포함될 수 있으므로, 검토 없이 공개 저장소에 올리지 않습니다. 원래 `fstab`도 새 장비의 디스크 구성을 확인한 뒤 적용해야 하며 그대로 덮어쓰는 복원 명령은 제공하지 않습니다.

## 완료한 검증과 남은 검증

| 항목 | 결과 |
|---|---|
| 호스트 압축 생성 | 완료 메시지 확인 |
| 컨테이너 commit 및 image save | 백업 이미지 ID와 완료 메시지 확인 |
| 두 gzip tar 구조 검사 | `tar -tzf` 통과 |
| Docker tar 구조 검사 | `tar -tf` 통과 |
| Windows 전송 후 SHA-256 | 5개 모두 일치, 사용자 PowerShell 출력 확인 |
| 새 환경에서 Docker load | 아직 미실행 |
| 백업 내부의 코드·HSV·모델 개별 추출 검증 | 아직 미실행 |
| 호스트 Python·OpenCV·GStreamer 재구성 | 아직 미실행 |
| 카메라·직렬 포트 및 실제 파지 | 아직 미실행 |

해시 일치는 전송 전후 파일이 동일하다는 근거입니다. 복원이 성공했다는 근거로 바꾸어 해석하지 않습니다. SHA-256 실제 값은 대화에 제출되지 않았으므로 이 문서에 임의의 값을 적지 않았습니다.

## 포맷 후 복원 순서

### 1. 대상 환경 준비

같은 Jetson 계열에서 기록한 OS/L4T와 장치 호환성을 확인합니다. Docker와 필요한 NVIDIA 런타임·카메라·직렬 접근 환경을 준비합니다. 호스트 드라이버와 JetPack은 Docker 이미지에 포함된 운영체제 전체 백업으로 간주하지 않습니다.

### 2. 백업을 새 장비에 복사하고 해시 확인

아래는 복사한 `omx_backup` 폴더 안에서 실행하는 Linux 명령입니다. 본 문서 작성 중 새 장비에서는 실행하지 않았습니다.

```bash
sha256sum -c SHA256SUMS.txt
```

5개 파일이 모두 OK인지 확인합니다.

### 3. 이미지를 불러오기

```bash
docker image load -i docker_environment.tar
docker image inspect omx-backup:preformat --format '{{.Id}} {{.Architecture}}'
```

기록한 백업 이미지 ID와 ARM64 계열인지 확인합니다. 이미지를 불러오는 작업과 컨테이너를 원래 설정으로 재생성하는 작업은 다릅니다.

### 4. 호스트 파일을 별도 폴더에 먼저 풀기

다음은 원래 경로를 즉시 덮어쓰지 않는 준비 예시입니다.

```bash
restore_dir="$HOME/omx_restore_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$restore_dir"
tar -xzf host_project.tar.gz -C "$restore_dir"
find "$restore_dir" -name omx_rgb_hsv.json -o -name omx_three_color_sequence.py
```

실제 HSV·최종 코드·URDF·로그가 있는지 확인하고 새 호스트의 사용자·경로를 정한 뒤 배치합니다. 원래 마운트 경로는 `/home/unicon/open_manipulator`였습니다.

### 5. 컨테이너 설정 대조

`container_settings.json`에서 Runtime, NetworkMode, Privileged, Devices, 마운트, 작업 디렉터리와 시작 명령을 확인합니다. 다음 연결은 원래 설정에서 관찰됐습니다.

| 호스트 | 컨테이너 |
|---|---|
| `/home/unicon/open_manipulator` | `/root/ros2_ws/src/open_manipulator` |
| `/home/unicon/open_manipulator/docker/workspace` | `/workspace` |
| `/dev` | `/dev` |
| `/dev/shm` | `/dev/shm` |
| `/tmp/.X11-unix` | `/tmp/.X11-unix` |
| `/tmp/.docker.xauth` | `/tmp/.docker.xauth` |
| `/var/run/robotis/agent_sockets/open_manipulator` | `/var/run/agent` |

표는 관찰 기록이며 새 장비에서 모두 존재한다는 뜻은 아닙니다. 특히 X11 인증 파일과 ROBOTIS agent 소켓은 새 세션에서 재생성·확인해야 합니다. 파일 내용을 받지 못한 상태에서 임의의 `docker run` 명령으로 원래 구성을 완전히 복원했다고 주장하지 않습니다.

### 6. 장비 없이 파일 확인부터 수행

복원 컨테이너 내부의 `/tmp/omx_sequence_robot.py`, `/tmp/omx_check_sdk` 및 관련 제어 파일을 확인합니다. 호스트에서 OpenCV·NumPy·카메라 취득이 가능한지, 컨테이너에서 SDK를 import할 수 있는지 확인합니다. 이후 직렬 장치와 모터 상태 조회, 카메라 보정·관측 검사를 진행하고 마지막에 실제 동작을 확인합니다.

[실행 가이드](04-running.md)의 모터 실행 명령은 이 준비가 완료된 배치에서 사용합니다.

## GitHub만으로 재현하려면 추가할 것

- 실제 `omx_rgb_hsv.json`의 내용 검토 후 공개 가능한 설정으로 등록
- 젯슨의 최종 실행 폴더와 현재 저장소 소스의 파일별 대조
- 실제 호스트 Python·OpenCV·NumPy·GStreamer 버전 및 빌드 정보
- 원래 inspect에서 필요한 항목만 추린 컨테이너 생성 스크립트
- 시연 영상과 아직 미전송인 사진·체크포인트
- 복원 실행 결과와 장치 재보정 기록

큰 환경 백업은 별도로 보관하고, GitHub에는 복원 방법과 공개 가능한 코드·설정·환경 명세를 함께 관리합니다.
