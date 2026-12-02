# 전체 코드 정의 목록

파일·함수명을 클릭하면 원본을 읽을 수 있습니다. 함수 설명은 소스 docstring을 우선 사용합니다. 세부 동작은 코드 안내와 구현 방법 문서를 함께 읽습니다.

## omx_carry_to_red.py

원본: [omx_carry_to_red.py](../robot/omx_carry_to_red.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `wait_arm_still` | [13](../robot/omx_carry_to_red.py#L13) | 원본 구현 참조 |
| `lift_goal` | [33](../robot/omx_carry_to_red.py#L33) | 원본 구현 참조 |
| `check_lift` | [43](../robot/omx_carry_to_red.py#L43) | 원본 구현 참조 |
| `confirm` | [49](../robot/omx_carry_to_red.py#L49) | 원본 구현 참조 |
| `main` | [60](../robot/omx_carry_to_red.py#L60) | 원본 구현 참조 |

## omx_disk_geometry.py

원본: [omx_disk_geometry.py](../robot/omx_disk_geometry.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `angles` | [41](../robot/omx_disk_geometry.py#L41) | 원본 구현 참조 |
| `mm` | [45](../robot/omx_disk_geometry.py#L45) | 원본 구현 참조 |
| `translation` | [50](../robot/omx_disk_geometry.py#L50) | 원본 구현 참조 |
| `rotation` | [55](../robot/omx_disk_geometry.py#L55) | 원본 구현 참조 |
| `fk` | [64](../robot/omx_disk_geometry.py#L64) | 원본 구현 참조 |
| `position` | [71](../robot/omx_disk_geometry.py#L71) | 원본 구현 참조 |
| `fit_xy` | [76](../robot/omx_disk_geometry.py#L76) | Least-squares proper 2-D rigid transform; no scale/shear/warping. |
| `map_xy` | [96](../robot/omx_disk_geometry.py#L96) | 원본 구현 참조 |
| `verify_urdf` | [102](../robot/omx_disk_geometry.py#L102) | 원본 구현 참조 |
| `ik_candidates` | [141](../robot/omx_disk_geometry.py#L141) | Analytic IK for supplied z-y-y-y-x chain; preserves pitch sum/roll. |
| `candidate` | [177](../robot/omx_disk_geometry.py#L177) | 원본 구현 참조 |
| `self_test` | [200](../robot/omx_disk_geometry.py#L200) | 원본 구현 참조 |
| `main` | [217](../robot/omx_disk_geometry.py#L217) | 원본 구현 참조 |

## omx_empty_bin_return.py

원본: [omx_empty_bin_return.py](../robot/omx_empty_bin_return.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `identify` | [10](../robot/omx_empty_bin_return.py#L10) | 원본 구현 참조 |
| `main` | [17](../robot/omx_empty_bin_return.py#L17) | 원본 구현 참조 |

## omx_fast_carry.py

원본: [omx_fast_carry.py](../robot/omx_fast_carry.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `ready_for_next` | [10](../robot/omx_fast_carry.py#L10) | 원본 구현 참조 |
| `release_once` | [16](../robot/omx_fast_carry.py#L16) | 원본 구현 참조 |
| `run_after_grasp` | [33](../robot/omx_fast_carry.py#L33) | 원본 구현 참조 |

## omx_fast_color_camera.py

원본: [omx_fast_color_camera.py](../robot/omx_fast_color_camera.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `run_robot` | [16](../robot/omx_fast_color_camera.py#L16) | 원본 구현 참조 |
| `circle_model` | [44](../robot/omx_fast_color_camera.py#L44) | 원본 구현 참조 |
| `main` | [58](../robot/omx_fast_color_camera.py#L58) | 원본 구현 참조 |

## omx_fast_color_robot.py

원본: [omx_fast_color_robot.py](../robot/omx_fast_color_robot.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `contact_delay_budget` | [28](../robot/omx_fast_color_robot.py#L28) | Budget the same bounded settling waits used by the real executor. |
| `wait_arm_still` | [32](../robot/omx_fast_color_robot.py#L32) | Bounded settle check. Same velocity threshold; no motion or ID16 writes. |
| `point` | [53](../robot/omx_fast_color_robot.py#L53) | 원본 구현 참조 |
| `configure` | [58](../robot/omx_fast_color_robot.py#L58) | 원본 구현 참조 |
| `solve_plan` | [63](../robot/omx_fast_color_robot.py#L63) | 원본 구현 참조 |
| `main` | [98](../robot/omx_fast_color_robot.py#L98) | 원본 구현 참조 |

## omx_gripper_once.py

원본: [omx_gripper_once.py](../robot/omx_gripper_once.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `signed` | [8](../robot/omx_gripper_once.py#L8) | 원본 구현 참조 |
| `Gripper` | [10](../robot/omx_gripper_once.py#L10) | 원본 구현 참조 |
| `Gripper.__init__` | [11](../robot/omx_gripper_once.py#L11) | 원본 구현 참조 |
| `Gripper.read` | [14](../robot/omx_gripper_once.py#L14) | 원본 구현 참조 |
| `Gripper.write` | [26](../robot/omx_gripper_once.py#L26) | 원본 구현 참조 |
| `Gripper.health` | [40](../robot/omx_gripper_once.py#L40) | 원본 구현 참조 |
| `Gripper.preflight` | [57](../robot/omx_gripper_once.py#L57) | 원본 구현 참조 |
| `Gripper.prepare` | [70](../robot/omx_gripper_once.py#L70) | 원본 구현 참조 |
| `Gripper.close_once` | [80](../robot/omx_gripper_once.py#L80) | 원본 구현 참조 |
| `Gripper.abort` | [120](../robot/omx_gripper_once.py#L120) | 원본 구현 참조 |

## omx_host_watch.py

원본: [omx_host_watch.py](../robot/omx_host_watch.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `HostWatch` | [5](../robot/omx_host_watch.py#L5) | 원본 구현 참조 |
| `HostWatch.__init__` | [6](../robot/omx_host_watch.py#L6) | 원본 구현 참조 |
| `HostWatch.check` | [19](../robot/omx_host_watch.py#L19) | 원본 구현 참조 |

## omx_predict_preview.py

원본: [omx_predict_preview.py](../robot/omx_predict_preview.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `Tracker` | [20](../robot/omx_predict_preview.py#L20) | 원본 구현 참조 |
| `Tracker.__init__` | [21](../robot/omx_predict_preview.py#L21) | 원본 구현 참조 |
| `Tracker.reset` | [29](../robot/omx_predict_preview.py#L29) | 원본 구현 참조 |
| `Tracker.update` | [33](../robot/omx_predict_preview.py#L33) | 원본 구현 참조 |
| `Tracker.rmse` | [90](../robot/omx_predict_preview.py#L90) | 원본 구현 참조 |
| `CircleTracker` | [93](../robot/omx_predict_preview.py#L93) | Geometry from past40s, angular velocity from past5s; no future data. |
| `CircleTracker.__init__` | [95](../robot/omx_predict_preview.py#L95) | 원본 구현 참조 |
| `CircleTracker.reset` | [99](../robot/omx_predict_preview.py#L99) | 원본 구현 참조 |
| `CircleTracker.update` | [103](../robot/omx_predict_preview.py#L103) | 원본 구현 참조 |
| `self_test` | [128](../robot/omx_predict_preview.py#L128) | 원본 구현 참조 |
| `main` | [147](../robot/omx_predict_preview.py#L147) | 원본 구현 참조 |

## omx_rgb_disk100.py

원본: [omx_rgb_disk100.py](../robot/omx_rgb_disk100.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `table_homography` | [39](../robot/omx_rgb_disk100.py#L39) | 원본 구현 참조 |
| `table_position` | [47](../robot/omx_rgb_disk100.py#L47) | 원본 구현 참조 |
| `color_mask` | [55](../robot/omx_rgb_disk100.py#L55) | 원본 구현 참조 |
| `quad_center` | [69](../robot/omx_rgb_disk100.py#L69) | Return actual contour quadrilateral and diagonal intersection, or None. |
| `detect` | [95](../robot/omx_rgb_disk100.py#L95) | 원본 구현 참조 |
| `open_camera` | [127](../robot/omx_rgb_disk100.py#L127) | 원본 구현 참조 |
| `main` | [158](../robot/omx_rgb_disk100.py#L158) | 원본 구현 참조 |

## omx_right_down_onego.py

원본: [omx_right_down_onego.py](../robot/omx_right_down_onego.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `load_control` | [20](../robot/omx_right_down_onego.py#L20) | 원본 구현 참조 |
| `make_robot` | [27](../robot/omx_right_down_onego.py#L27) | 원본 구현 참조 |
| `near` | [65](../robot/omx_right_down_onego.py#L65) | 원본 구현 참조 |
| `main` | [68](../robot/omx_right_down_onego.py#L68) | 원본 구현 참조 |

## omx_sequence_overlay.py

원본: [omx_sequence_overlay.py](../robot/omx_sequence_overlay.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `pixel` | [7](../robot/omx_sequence_overlay.py#L7) | 원본 구현 참조 |
| `annotate` | [14](../robot/omx_sequence_overlay.py#L14) | 원본 구현 참조 |

## omx_sequence_robot.py

원본: [omx_sequence_robot.py](../robot/omx_sequence_robot.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `contact_delay_budget` | [28](../robot/omx_sequence_robot.py#L28) | Budget the same bounded settling waits used by the real executor. |
| `wait_arm_still` | [32](../robot/omx_sequence_robot.py#L32) | Bounded settle check. Same velocity threshold; no motion or ID16 writes. |
| `point` | [53](../robot/omx_sequence_robot.py#L53) | 원본 구현 참조 |
| `configure` | [58](../robot/omx_sequence_robot.py#L58) | 원본 구현 참조 |
| `solve_plan` | [63](../robot/omx_sequence_robot.py#L63) | 원본 구현 참조 |
| `move_with_stage_tolerance` | [98](../robot/omx_sequence_robot.py#L98) | 원본 구현 참조 |
| `main` | [113](../robot/omx_sequence_robot.py#L113) | 원본 구현 참조 |

## omx_sequence_tracking.py

원본: [omx_sequence_tracking.py](../robot/omx_sequence_tracking.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `checked_model` | [8](../robot/omx_sequence_tracking.py#L8) | 원본 구현 참조 |
| `Reacquire` | [15](../robot/omx_sequence_tracking.py#L15) | Reuse initial geometry, but estimate fresh phase/speed from post-return images. |
| `Reacquire.__init__` | [17](../robot/omx_sequence_tracking.py#L17) | 원본 구현 참조 |
| `Reacquire.update` | [19](../robot/omx_sequence_tracking.py#L19) | 원본 구현 참조 |
| `RemovalGuard` | [43](../robot/omx_sequence_tracking.py#L43) | 원본 구현 참조 |
| `RemovalGuard.__init__` | [44](../robot/omx_sequence_tracking.py#L44) | 원본 구현 참조 |
| `RemovalGuard.update` | [45](../robot/omx_sequence_tracking.py#L45) | 원본 구현 참조 |
| `verify_completion` | [50](../robot/omx_sequence_tracking.py#L50) | 원본 구현 참조 |

## omx_three_color_sequence.py

원본: [omx_three_color_sequence.py](../robot/omx_three_color_sequence.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `Sequence` | [15](../robot/omx_three_color_sequence.py#L15) | 원본 구현 참조 |
| `Sequence.__init__` | [16](../robot/omx_three_color_sequence.py#L16) | 원본 구현 참조 |
| `Sequence.event` | [23](../robot/omx_three_color_sequence.py#L23) | 원본 구현 참조 |
| `Sequence.open` | [26](../robot/omx_three_color_sequence.py#L26) | 원본 구현 참조 |
| `Sequence.observe` | [27](../robot/omx_three_color_sequence.py#L27) | 원본 구현 참조 |
| `Sequence.show` | [39](../robot/omx_three_color_sequence.py#L39) | 원본 구현 참조 |
| `Sequence.prepare` | [50](../robot/omx_three_color_sequence.py#L50) | 원본 구현 참조 |
| `Sequence.execute` | [109](../robot/omx_three_color_sequence.py#L109) | 원본 구현 참조 |
| `Sequence.verify_empty` | [123](../robot/omx_three_color_sequence.py#L123) | 원본 구현 참조 |
| `Sequence.run` | [135](../robot/omx_three_color_sequence.py#L135) | 원본 구현 참조 |
| `main` | [147](../robot/omx_three_color_sequence.py#L147) | 원본 구현 참조 |

## omx_workspace_pregrasp.py

원본: [omx_workspace_pregrasp.py](../robot/omx_workspace_pregrasp.py)

| 정의 | 소스 줄 | 설명 |
|---|---|---|
| `weights` | [22](../robot/omx_workspace_pregrasp.py#L22) | 원본 구현 참조 |
| `interpolated` | [48](../robot/omx_workspace_pregrasp.py#L48) | 원본 구현 참조 |
| `goals` | [61](../robot/omx_workspace_pregrasp.py#L61) | 원본 구현 참조 |
| `configure_bounds` | [81](../robot/omx_workspace_pregrasp.py#L81) | 원본 구현 참조 |

## omx_batch_config.m

원본: [omx_batch_config.m](../simulation/matlab/omx_batch_config.m)

| 함수 선언 | 소스 줄 |
|---|---|
| `opts = omx_batch_config(preset)` | [1](../simulation/matlab/omx_batch_config.m#L1) |

## omx_batch_selftest.m

원본: [omx_batch_selftest.m](../simulation/matlab/omx_batch_selftest.m)

| 함수 선언 | 소스 줄 |
|---|---|
| `omx_batch_selftest` | [1](../simulation/matlab/omx_batch_selftest.m#L1) |

## omx_comparison_config.m

원본: [omx_comparison_config.m](../simulation/matlab/omx_comparison_config.m)

| 함수 선언 | 소스 줄 |
|---|---|
| `o=omx_comparison_config(preset)` | [1](../simulation/matlab/omx_comparison_config.m#L1) |

## omx_comparison_selftest.m

원본: [omx_comparison_selftest.m](../simulation/matlab/omx_comparison_selftest.m)

| 함수 선언 | 소스 줄 |
|---|---|
| `omx_comparison_selftest` | [1](../simulation/matlab/omx_comparison_selftest.m#L1) |

## omx_predict_core.m

원본: [omx_predict_core.m](../simulation/matlab/omx_predict_core.m)

| 함수 선언 | 소스 줄 |
|---|---|
| `out = omx_predict_core(action, varargin)` | [1](../simulation/matlab/omx_predict_core.m#L1) |
| `cfg = defaults()` | [40](../simulation/matlab/omx_predict_core.m#L40) |
| `validateConfig(c)` | [50](../simulation/matlab/omx_predict_core.m#L50) |
| `v = truthAt(c, t)` | [84](../simulation/matlab/omx_predict_core.m#L84) |
| `s = advance(s)` | [100](../simulation/matlab/omx_predict_core.m#L100) |
| `s = assimilate(s, sample)` | [139](../simulation/matlab/omx_predict_core.m#L139) |
| `x = regression(obs, window, minObs)` | [191](../simulation/matlab/omx_predict_core.m#L191) |
| `s = arm(s)` | [209](../simulation/matlab/omx_predict_core.m#L209) |
| `a = wrapAngle(a)` | [233](../simulation/matlab/omx_predict_core.m#L233) |

## omx_run_batch.m

원본: [omx_run_batch.m](../simulation/matlab/omx_run_batch.m)

| 함수 선언 | 소스 줄 |
|---|---|
| `report = omx_run_batch(preset, outputParent, overrides)` | [1](../simulation/matlab/omx_run_batch.m#L1) |
| `s=advanceTo(s,deadline)` | [165](../simulation/matlab/omx_run_batch.m#L165) |
| `validateOptions(o)` | [174](../simulation/matlab/omx_run_batch.m#L174) |
| `summary=makeSummary(t,nConditions,names)` | [210](../simulation/matlab/omx_run_batch.m#L210) |
| `summary=makeOverall(t,names)` | [233](../simulation/matlab/omx_run_batch.m#L233) |
| `writeCheckpoint(folder,completedRows,schema,opts,plan,completedTrials,gridIndex)` | [247](../simulation/matlab/omx_run_batch.m#L247) |
| `[average,rmse,med,p95,worst]=metrics(x)` | [254](../simulation/matlab/omx_run_batch.m#L254) |
| `plotResults(t,summary,names,colors,outDir)` | [267](../simulation/matlab/omx_run_batch.m#L267) |
| `writeRunNotes(folder,o,plan,elapsed,plotMessage)` | [298](../simulation/matlab/omx_run_batch.m#L298) |

## omx_run_comparison.m

원본: [omx_run_comparison.m](../simulation/matlab/omx_run_comparison.m)

| 함수 선언 | 소스 줄 |
|---|---|
| `report=omx_run_comparison(preset,outputParent,overrides)` | [1](../simulation/matlab/omx_run_comparison.m#L1) |
| `validatePlanOptions(o)` | [108](../simulation/matlab/omx_run_comparison.m#L108) |
| `cases=buildCases(o)` | [137](../simulation/matlab/omx_run_comparison.m#L137) |
| `t=caseManifest(cases)` | [185](../simulation/matlab/omx_run_comparison.m#L185) |
| `t=pairedDifferences(raw)` | [198](../simulation/matlab/omx_run_comparison.m#L198) |
| `errors=makeComparisonFigures(summary,o,folder)` | [218](../simulation/matlab/omx_run_comparison.m#L218) |
| `groupedLines(t,facets,xvalues,kind,names,colors,path)` | [256](../simulation/matlab/omx_run_comparison.m#L256) |
| `heatmaps(t,o,names,path)` | [285](../simulation/matlab/omx_run_comparison.m#L285) |
| `perMethod(t,o,name,method,path)` | [315](../simulation/matlab/omx_run_comparison.m#L315) |
| `sensitivityFigure(t,o,names,colors,path)` | [334](../simulation/matlab/omx_run_comparison.m#L334) |
| `y=valuesAt(t,method,field,xvalues,metric)` | [369](../simulation/matlab/omx_run_comparison.m#L369) |
| `saveFigure(fig,path)` | [380](../simulation/matlab/omx_run_comparison.m#L380) |
| `value=effectiveNoise(cfg)` | [384](../simulation/matlab/omx_run_comparison.m#L384) |
| `writeNotes(folder,o,plan,elapsed,plotErrors)` | [391](../simulation/matlab/omx_run_comparison.m#L391) |

## omx_selftest.m

원본: [omx_selftest.m](../simulation/matlab/omx_selftest.m)

| 함수 선언 | 소스 줄 |
|---|---|
| `omx_selftest` | [1](../simulation/matlab/omx_selftest.m#L1) |
| `s=runUntil(s,deadline)` | [85](../simulation/matlab/omx_selftest.m#L85) |

## omx_turntable_demo.m

원본: [omx_turntable_demo.m](../simulation/matlab/omx_turntable_demo.m)

| 함수 선언 | 소스 줄 |
|---|---|
| `omx_turntable_demo` | [1](../simulation/matlab/omx_turntable_demo.m#L1) |
| `v=onOff(condition)` | [334](../simulation/matlab/omx_turntable_demo.m#L334) |
