확인한 기본 속도로 복원한 세 색 연속 분류 통합본

BUILD restored_20261130_v1
처음 세 색 연속 성공한 기본속도와 예측시간예산, 빠른 인계방식을 유지한다.
이후 수정 중 필요한 두 항목만 통합한다:
1 파지직전ID12 도착허용60raw. 다른단계50raw로복원,ID14는기존75.
2 요청한ID14~16 소프트웨어전압3.0~7.0V 경고범위. 하드웨어전압보호와오류차단 유지.
전압정격을바꾸는것이아니며실제공급전압은권장5V를유지한다.
목표위치와측정위치가실제로같아지는보정은아니다.
타임아웃이면arrival_failed_details에목표/실제/오차/허용값을자동기록한다.

팔 이동V35/A10, 최소3초, 마지막하강V20/A8, 첫상승V30/A10 최소1.8초.
처리여유0.5초, 구간별안정여유0.8초. 닫힘지연0.86초.
닫힘2100, 접촉위치150mA, 열림3000토크ON. 접촉후2초대기나프로그램전환 없음.
빨강파랑초록 순서, 최초40초관측, 복귀후다음색5초 재관측. P한번으로시작.
빈닫힘/지속움직임/모델불량/하드웨어오류이면중단하고다음색으로넘어가지않는다.

cd ~/Downloads
unzip -o omx_three_color_sequence_restored_test.zip -d omx_three_color_sequence_restored_test
cd omx_three_color_sequence_restored_test
for f in omx_sequence_robot.py omx_fast_carry.py omx_carry_to_red.py omx_gripper_once.py omx_host_watch.py omx_workspace_pregrasp.py omx_right_down_onego.py omx_disk_geometry.py; do
    docker cp "$f" open_manipulator:/tmp/
done
/usr/bin/python3 omx_three_color_sequence.py --config ../omx_rgb_hsv.json --run

관측자세/열린빈그리퍼/오류0/Wizard해제. 기존성공원판속도와배치를유지한다.
원판은기존시험처럼계속회전한다. 모든원판위치의충돌이검증된것은아니다.
처음sequence_started와trial_started에동일BUILD_ID가표시되는지확인할수있다.
이번전체묶음에는전압패치가이미포함되어있다. 다른패치를다시덮어쓰지않는다.

화면 표시 추가: 작은 점은현재 검출중심,색상십자는10.98초뒤원운동예측중심,
주황원은현재실행대상색의예측십자,노란십자는원판원점이다. 아래에현재/예측XY를표시한다.
첫관측에는준비된세색의예측을각각표시하고,복귀후재관측에는다음대상색의새예측만표시한다.
관측이끊기거나재관측준비중에는오래된예측을표시하지않는다.
표시십자는고정10.98초미리보기이며최종로봇파지목표와동일하다는뜻은아니다.
실제목표는기존처럼실행직전팔이동시간과함께다시계산한다. 모터제어파일은이화면추가로변경하지않는다.
기존통합본사용자는압축해제후같은명령으로실행하면된다. 이화면추가때문에Docker파일을재복사할필요는없다.
