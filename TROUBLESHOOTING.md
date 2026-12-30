# Troubleshooting Log

OMX 프로젝트(`/home/lye/OMX`) 개발·설치·연동 과정에서 발생한 문제와 해결 방법을 기록하는 문서입니다.

---

## 1. VLM 검사 바운딩 박스가 우측 하단으로 밀리거나 잘리는 문제

- **발생 시점**: Vision Studio에서 `qwen3.5:9b`로 `🎯 VLM 검사` 실행 시
- **증상**: VLM이 부품과 결함(구멍)은 정상적으로 판정했지만, 화면에 그려진 바운딩 박스가 실제 부품 위치와 어긋나 우측 하단으로 쏠리거나 프레임 경계(`640×480`)에 찌그러짐.
- **원인**: Qwen3.5 계열 VLM은 그라운딩 좌표를 **`0~1000` 정규화 좌표**로 출력하는 특성이 있는데, 초기 파서(`pendant/backend/vision/vlm_client.py`)가 이를 `640×480` 픽셀 좌표로 그대로 해석함.
- **해결**:
  - `pendant/backend/vision/vlm_client.py`의 `parse_vlm_inspection()`에서 `0~1000` 및 `0~1` 정규화 좌표를 이미지 해상도 `(W, H)` 픽셀로 자동 변환하도록 수정 (`coord_scale="norm1000"`).
  - 시스템 프롬프트의 `bbox` 규격도 `0~1000` 정규화 좌표로 통일.
  - 수정 후 백엔드 서버(`bash ./run.sh`) 재시작으로 반영 확인.

---

## 2. VLM 단독 추론 시 회전 각도(`θ`) 및 정밀 위치 오차

- **발생 시점**: `job_vlm` 결과의 로봇 좌표(`X, Y, Z, Roll`) 확인 시
- **증상**: 양불 판정(`PASS/FAIL`)과 대략적인 위치는 잘 찾으나, 회전 각도(`angle_deg`)가 실제 각도(`20° / -35°`)와 크게 차이 남(`-15°` 등).
- **원인**: VLM은 의미적 판단과 대략적인 바운딩 박스 추출에는 강하지만, 픽셀 단위 중심이나 기하학적 회전 각도를 수학적으로 계산하지 않고 추정함.
- **해결 / 권장 방향**:
  - 대략적 위치 판별·양불 판단·자연어 질의는 `VLM` 활용.
  - 정밀한 `X, Y, θ`가 필요한 로봇 파지 작업은 **VLM(ROI·의미 판정) + 기존 CV(PCA 모멘트 계산으로 중심·각도 정밀 보정) 하이브리드** 또는 `Color` / `YOLO` 검출기와 병행 사용.

---

## 3. 로컬 Ollama 서버 연결 실패 (`could not connect to ollama server`)

- **발생 시점**: `ollama pull` / `ollama run` 또는 Vision Studio `VLM` 탭에서 오프라인 표시될 때
- **증상**: `Error: could not connect to ollama server, run 'ollama serve' to start it` 또는 UI에 `Ollama 오프라인` 표시.
- **원인**: 관리자 권한 없이 설치하는 **B. 내 폴더에 풀기(`~/.local/bin/ollama`)** 방식은 PC 부팅 시 서버가 자동 실행되지 않음.
- **해결**:
  - 별도 터미널에서 아래 명령어로 로컬 추론 서버(`127.0.0.1:11434`)를 먼저 실행하고, 작업하는 동안 터미널을 유지:
    ```bash
    ~/.local/bin/ollama serve
    ```

---

## 4. 12GB VRAM 환경(RTX 4070 SUPER)에서 VLM 모델 선택 및 속도 저하 예방

- **환경**: NVIDIA GeForce RTX 4070 SUPER (총 12 GB / Ollama 인식 `11.6 GiB`, 가용 여유 약 `9.3 GiB`)
- **원인**: 모델 파일 크기 외에 이미지 인코더·KV 캐시 오버헤드(약 1.5~2.5 GB)가 추가로 필요하므로, `gemma4:12b`(7.7 GB) 이상을 로드하면 여유 VRAM을 초과해 CPU 오프로딩이 발생하며 응답 속도가 급격히 느려짐.
- **해결**:
  - 기본 모델로 100% GPU 적재가 가능한 **`qwen3.5:9b` (6.6 GB)** 채택.
  - YOLO, 시뮬레이터 등 GPU를 쓰는 다른 프로그램과 동시 실행 시 VRAM이 부족하면 **`qwen3.5:4b` (3.3 GB)**로 전환해 사용.

---

## 5. GitHub Push 인증 오류 및 `gh auth login` 브라우저 인증 실패

- **증상**:
  1. `git push -u origin main` 실행 시 GitHub 계정 비밀번호로 인증 불가.
  2. `gh auth login`에서 `Login with a web browser` 선택 시 `failed to authenticate via web browser: ... (request_failed)` 발생.
- **원인**: GitHub HTTPS Push는 계정 비밀번호 대신 Personal Access Token(PAT) 또는 `gh` CLI 인증이 필요하며, 우분투 기본 `gh` 버전에서 브라우저 디바이스 인증이 일시 실패할 수 있음.
- **해결**:
  - `sudo apt install -y gh` 설치 후 `gh auth login` 재시도 또는 **Personal Access Token (`repo` 권한)** 발급 후 `Paste an authentication token` 방식으로 로그인.
  - 인증 완료 후 `git push -u origin main`으로 정상 푸시.

---

## 6. 실물 OMX-F 드라이버 연결 실패 (`There is no status packet!`) 및 `init_position` 미동작

- **발생 시점**: PC 재부팅 후 `open_manipulator` 컨테이너에서 OMX-F 팔로워 드라이버 실행 시
- **증상**: `TxRxResult] There is no status packet!`, `[comm_id:11][ID:11] Cannot connect communication port!` 에러로 `ros2_control_node`가 종료되거나, 드라이버 실행 후 초기 자세로 일어나지 않음.
- **원인**: 리더(`/dev/ttyACM0`)·팔로워(`/dev/ttyACM1`) USB 포트 번호가 고정되지 않아 잘못된 포트를 열거나 호스트 프로세스가 시리얼 포트를 점유함. 또한 `omx_f_follower_ai.launch.py`의 기본값이 `init_position:=false`.
- **해결**:
  - `twin_drawing/server.py --find omx_f`로 팔로워 USB 포트를 자동 감지하고 `port_name:=/dev/ttyACM1 init_position:=true`로 실행하도록 `pendant/backend/hal/bringup_manager.py`의 원클릭 시스템 준비(`🚀 시스템 준비`)에 통합.

---

## 7. 실물(Real) 모드 Jog 축 버튼(`J2` 등) 클릭 불가 및 로봇 미동작

- **발생 시점**: `RealRosDockerBackend`로 실물 OMX-F를 연결해 티칭 펜던트 Jog를 조작할 때
- **증상**:
  1. `J1`은 움직이나 `J2` 등 다른 축 선택 버튼이 눌리지 않음.
  2. 실물 OMX-F가 명령에 반응하지 않거나 인라인 브릿지 실행 시 `SyntaxError` 발생.
- **원인**:
  1. 30 Hz `/joint_states` 수신마다 `renderJogAxes()`·`renderCockpit()`가 `.innerHTML`을 통째로 덮어써 클릭 이벤트가 유실됨.
  2. `omx_f_follower_ai.launch.py`는 `/arm_controller/joint_trajectory`를 `/leader/joint_trajectory`(6관절: `joint1~5`, `gripper_joint_1`)로 리매핑함.
  3. `json.dumps(_INLINE_ROS_BRIDGE)`가 개행 문자를 그대로 bash에 넘겨 구문 오류가 발생함.
- **해결**:
  - `pendant/frontend/js/app.js`: 버튼 DOM을 최초 1회만 생성하고 이후에는 `.textContent`와 `.classList`만 갱신하도록 수정.
  - `pendant/backend/hal/hardware_hal.py`: `shlex.quote(_INLINE_ROS_BRIDGE)` 적용 및 6관절 궤적을 `/leader/joint_trajectory`와 `/arm_controller/joint_trajectory` 양쪽에 동시 발행하도록 수정.

---

## 8. LeRobot ACT 모방학습 정책(`act_stack_box_v2`) `LOAD` / `START` 실패 및 실물 미동작

- **발생 시점**: 티칭 펜던트에서 Cyclo `/policy/inference_command`로 학습된 ACT 체크포인트(`060000`) 실행 시
- **증상**: `unknown policy id 'lerobot/act'`, `policy already loaded - UNLOAD first` 에러 발생, 또는 `START` 후에도 로봇이 움직이지 않음.
- **원인**:
  1. Cyclo의 정책 ID 규격은 슬래시(`/`)가 아닌 콜론(`lerobot:act`).
  2. 기존 GPU 메모리에 로드된 정책을 `STOP`→`UNLOAD` 하지 않고 `LOAD`를 재호출함.
  3. `START`(`command: 1`)·`RESUME`(`command: 3`) 요청 시 `publish_to_robot=True`를 명시하지 않으면 기본값 `False`로 로봇에 명령이 발행되지 않음.
  4. `cyclo_intelligence`와 `lerobot_server`는 `ROS_DOMAIN_ID=38` + `rmw_zenoh_cpp`에서 동작하며, 손목 카메라(`/dev/video2`) 15 Hz 이미지를 `/camera1/image_raw/compressed`로 발행해야 함.
- **해결**:
  - `pendant/backend/integrations/policy_bridge.py`: `policy_id="lerobot:act"` 적용, `LOAD` 전 자동 `STOP→UNLOAD` 선행, `START/RESUME` 시 `publish_to_robot=True` 명시, `ROS_DOMAIN_ID=38` 통일.
  - `pendant/backend/hal/hardware_hal.py`: `/camera1/image_raw/compressed` 15 Hz 이미지 퍼블리셔 추가.

---

## 9. 통합 리팩토링 후 `StudioManager` 로드 실패 및 `pause_usb()` `TypeError`

- **발생 시점**: `omx_pendant`와 디지털 트윈·펜 드로잉을 단일 서버(`:8100`)로 통합 리팩토링한 직후
- **증상**: UI에 `StudioManager가 로드되지 않았습니다`가 표시되거나, 프리셋 실행 시 `TypeError: TwinHubAdapter.pause_usb() missing 1 required positional argument: 'paused'` 발생.
- **원인**: `twin_drawing/studio_api.py`의 실제 클래스명은 `StudioController`이며, 내부에서 인자 없는 `hub.pause_usb()`와 `hub.put(arm, deg, hz)` 메서드를 호출함.
- **해결**:
  - `pendant/backend/integrations/twin_bridge.py`: `StudioController`를 임포트하고 `pause_usb(self, paused: bool = True)` 기본값 및 `put()` 래퍼 메서드 추가.

---

## 10. 펜던트·디지털 트윈·펜 드로잉 간 터미널/포트 충돌 (`7447 Address already in use`, USB 충돌)

- **발생 시점**: 펜던트에서 `🚀 시스템 준비`를 켠 뒤 펜 드로잉 또는 디지털 트윈(리더+팔로워) 프리셋 버튼을 눌렀을 때
- **증상**: `rmw_zenohd` 실행 시 `tcp/[::]:7447: Address already in use (os error 98)` 에러로 종료되거나, 팔로워 단독 드라이버와 리더+팔로워(`omx_ai.launch.py`)가 동시에 `/dev/ttyACM1`을 열어 통신 실패 발생.
- **원인**: 각 화면의 터미널 실행 버튼이 이미 동작 중인 공통 인프라(Zenoh `7447`, 팔 드라이버)를 확인하지 않고 중복 실행하며, 화면마다 `ROS_DOMAIN_ID`가 달랐음.
- **해결**:
  - `twin_drawing/studio_api.py`, `pendant/backend/hal/bringup_manager.py`: 모든 실행 경로를 `ROS_DOMAIN_ID=38` + `rmw_zenoh_cpp`로 통일.
  - `_port_open(7447)`, `_container_proc_running()`, `_detect_driver_mode()` 검사를 추가해 이미 실행 중인 서비스는 자동 재사용하고, 팔로워 단독 ↔ 리더+팔로워(`omx_ai.launch.py`) 전환 시 기존 드라이버만 안전하게 종료 후 전환하도록 구현.
  - `pendant/backend/core/controller.py`: 화면 간 단일 제어권(Single-Master) 자동 양보 로직 연결.

---

## 11. E-STOP을 눌러도 로봇이 즉시 멈추지 않고 떨리는 현상 및 브릿지 잔여 프로세스 누적

- **발생 시점**: 실물 모드 동작 중 상단 `E-STOP` 버튼을 눌렀을 때
- **증상**: E-STOP 반응이 최대 4초 지연되고 로봇팔이 부들부들 떨리며 멈추지 않음. 컨테이너 내부에 `omx_pendant_bridge`와 `/rt_estop` 프로세스가 여러 개 잔존함.
- **원인**:
  1. `twin_drawing/studio_api.py`의 `ros2 topic pub --once /rt_estop`가 구독자가 없을 때 4초간 블로킹되며 락을 점유함.
  2. `pendant/backend/core/controller.py`의 `trigger_estop()`이 실시간 모터 위치가 아닌 이전 `self.q_deg`로 정지 명령을 보내 외부 퍼블리셔와 충돌함.
  3. `policy_bridge.py`의 `stop()`이 `IDLE` 상태일 때 Cyclo에 `STOP`을 보내지 않았고, `ros2_control`의 `arm_controller`가 계속 `active` 상태로 남아 있었음.
  4. `hardware_hal.py`의 인라인 브릿지가 `stdin` EOF 시 `rclpy.spin()`을 종료하지 않아 서버 종료 후에도 잔여 프로세스가 남음.
- **해결**:
  - `pendant/backend/core/controller.py`: E-STOP 시 실시간 `real_hal.get_state()`로 즉시 홀드하고, 락 밖에서 비동기로 Cyclo `STOP`(`force_ros=True`) + 드로잉/리더 종료 + `arm_controller`를 `inactive`로 즉시 차단(해제 시 `active` 자동 복구).
  - `twin_drawing/studio_api.py`: `ros2 topic pub -w 0 --times 1 /rt_estop` 비동기 실행으로 변경.
  - `pendant/backend/hal/hardware_hal.py`: `set_arm_controller_active()` 추가 및 `stdin` EOF 시 `os._exit(0)` 종료 처리.

---

## 12. 펜 드로잉 실물 미동작(`T2` 100 Hz 간섭), 3D 시뮬레이션 미동기화(`/twin/events` 404), 집게 미닫힘

- **발생 시점**: `omx_f_follower_ai.launch.py` 드라이버 위에서 펜 드로잉(`/twin/drawing.html`)을 실행할 때
- **증상**:
  1. `T3 (Rust RT Controller)`가 궤적을 생성해도 실물 로봇팔이 움직이지 않음.
  2. 실물 로봇이 움직여도 웹 3D 시뮬레이션 화면 속 로봇팔이 정지해 있음.
  3. 그리기 시작 시 실물 그리퍼(집게)가 펜을 잡도록 닫히지 않음.
- **원인**:
  1. `omx_rt_bridge_node.py`가 `/arm_controller/joint_trajectory`(5관절)로만 발행해 `omx_f_follower_ai`의 `/leader/joint_trajectory`(6관절)로 전달되지 않았고, 함께 켜진 `T2 (omx_movel_controller_node)`가 `/leader/joint_trajectory`에 100 Hz로 현재 정지 자세를 계속 덮어써 `T3` 명령을 취소시킴.
  2. `twin_drawing/web/drawing-page.js`와 `app.js`가 상대 경로 `new EventSource('events')`(= `/twin/events`)로 연결하는데, `server.py`가 `/events`만 라우팅해 `/twin/events`가 404 반환됨.
  3. `_close_gripper_for_pen()`이 `/gripper_controller`로만 닫기 명령을 보내고, 궤적 발행 시 열려 있던 `gripper_joint_1` 각도(`40°`)를 그대로 유지함.
- **해결**:
  - `twin_drawing/ros_nodes/omx_rt_bridge_node.py`: 궤적·E-STOP 명령을 `/arm_controller/joint_trajectory`와 `/leader/joint_trajectory`(6관절) 양쪽에 발행하고, 그리기 시작 시 `gripper_joint_1`을 `0.05 rad`로 닫아 궤적 전체 동안 유지하도록 수정.
  - `twin_drawing/studio_api.py`: Rust RT 드로잉 프리셋에서 `T2` 실행을 제외하고 `T3` 시작 시 `omx_movel_controller_node`를 자동 종료.
  - `pendant/backend/core/server.py`: `route in ("/events", "/twin/events")`로 SSE 스트림 라우팅 추가.

---

## 13. 하단 실행 버튼 글씨 잘림(`▶ P`, `■ ST`) 및 웹뷰 CSS 캐시 미반영

- **발생 시점**: 티칭 펜던트 UI 개편(Color 1 Slate Cobalt 태블릿 HMI) 및 `1280×800` 레이아웃 검증 시
- **증상**: 하단 `▶ PLAY`, `■ STOP` 버튼 글씨가 잘리고, CSS 수정 후 새로고침해도 이전 스타일이 유지됨.
- **원인**: 기존 `.exec-btn { width: 34px; }` 규칙이 새 버튼 스타일을 덮어썼고, 브라우저/웹뷰가 쿼리 파라미터 없는 `dart.css`·`app.js`를 캐시함.
- **해결**:
  - `pendant/frontend/css/dart.css`: `width: auto; min-width: ...`로 수정해 버튼 글씨 잘림 해결.
  - `pendant/frontend/index.html`: 정적 자산 링크에 `?v=...` 캐시 버스팅 쿼리 파라미터 적용.

---

## 14. 펜 드로잉 상단 내비게이션 탭 버튼 세로 잘림

- **발생 시점**: 펜 드로잉 화면(`twin_drawing/web/drawing.html`) 진입 시
- **증상**: 우측 패널(`#panel`) 상단의 `팔 두 개 / 휴머노이드 / 펜 드로잉` 탭 버튼 높이가 세로로 압축되며 버튼 하단 글자가 잘림.
- **원인**: `#panel`이 세로 flex 컨테이너(`display: flex; flex-direction: column`)로 설정되어 있으나, `<nav class="studio-nav-3">`에 `overflow: hidden`만 있고 `flex-shrink: 0`이 빠져 있어 내부 스크롤 콘텐츠가 길어질 때 높이가 축소됨.
- **해결**:
  - `twin_drawing/web/style.css`에 `#panel > h1, #panel > nav, #panel > #studio-toast { flex-shrink: 0; }` 추가.

---

## 15. 실물 OMX-F 모터 기종 혼합(`XL430-W250` 전류 제어 미지원)으로 인한 중력보상 방식 제약

- **발생 시점**: 실물 OMX-F(`/dev/ttyACM0`, OpenRB-150)에 URDF 기반 중력보상 및 RAM 소프트게인 설계 시
- **증상**: `dxl.py`로 실제 모터 모델(주소 `0`)과 운영 모드(주소 `11`)를 조회한 결과, ID 11~13은 `XL430-W250`(모드 `4/3`, 전류 센서 없음), ID 14~15는 `XL330-M288`(모드 `3`), ID 16(그리퍼)만 모드 `5`(전류 기반 위치 제어)로 확인되어 팔 관절 전체에 전류/토크 직접 제어 불가.
- **원인**: `XL430-W250`은 하드웨어적으로 전류 제어(모드 `0`, `5`)를 지원하지 않음.
- **해결**:
  - `rt_controller/src/gravity.rs`: `omx_f.urdf`의 `link1~7` 질량·CoM 기반 해석적 중력 토크 $\tau_g(q)$를 계산하되, 팔 관절(ID 11~15)은 위치 제어 처짐 보상 오프셋 $\Delta q_g = \text{clip}(\tau_g / K_p)$로 적용하도록 설계.

---

## 16. Mock `ros2_control` 외부 PID 발산 진동 및 Jazzy `JointTrajectoryController` 종단 속도 거부

- **발생 시점**: Rust 실시간 제어기(`omx_rt_ctrl`)를 `omx_f.launch.py use_mock_hardware:=true`에 연동해 도형을 그릴 때
- **증상**:
  1. 초기 연동 시 팔이 제자리에서 심하게 떨리며 공중에 궤적 점이 사방으로 흩뿌려짐.
  2. 보간 개선을 위해 `JointTrajectoryPoint.velocities`를 채워 보내자 팔이 미세하게 부들부들거리기만 하고 이동하지 않음.
- **원인**:
  1. 물리 관성·중력 처짐이 없고 약 20 ms 통신 지연만 있는 Mock 위치 추종기에 `pid_kp = 1.1`과 중력 오프셋을 그대로 적용해 이산 피드백이 발산($|K_p| > 1$).
  2. ROS 2 Jazzy의 `JointTrajectoryController`는 기본 설정(`allow_nonzero_velocity_at_trajectory_end: false`)상 마지막 점의 `velocities`가 0이 아닌 궤적 메시지를 전량 거부(드랍)함.
- **해결**:
  - `rt_controller/src/daemon.rs`: `--mock` / `--real` 모드 분리 및 지연 환경 안정 이득(`pid_kp < 0.3`) 적용, Mock 모드에서는 중력 오프셋 비활성화.
  - `twin_drawing/ros_nodes/omx_rt_bridge_node.py`: `JointTrajectoryPoint.velocities`를 비우고 `positions`와 `time_from_start`만 전송하도록 수정.

---

## 17. Rust RT 데몬 UDP 포트 충돌(`<defunct>`) 및 실물 USB↔ROS Mock 화면 깜빡임

- **발생 시점**: `전체 실행` 재실행 및 실물 OMX-F USB가 꽂힌 상태에서 Mock 시뮬레이션 구동 시
- **증상**:
  1. 새 `T3` 실행 시 `omx_rt_ctrl`이 `<defunct>`로 즉시 종료되어 팔이 접힌 초기 자세에서 움직이지 않음.
  2. Mock 시뮬레이션으로 원을 그리는 동안 3D 화면의 팔이 0.5초마다 `[접힌 자세 ↔ 원 그리는 자세]`로 번갈아 깜빡임.
- **원인**:
  1. 이전 `omx_rt_bridge_node`/`omx_rt_ctrl` 프로세스가 UDP 포트(`18701/18702`)를 점유한 채 남아 새 데몬 바인딩 실패.
  2. 호스트 `server.py`가 50 Hz로 읽는 실물 USB(`/dev/ttyACM0`, 접힌 자세)와 Docker ROS 브리지가 30 Hz로 보내는 Mock 시뮬레이션 각도가 동시에 `Hub.arms['omx_f']`를 덮어씀.
- **해결**:
  - `twin_drawing/studio_api.py`: `T3` 실행 전 기존 `omx_rt_bridge_node|omx_rt_ctrl` 자동 종료 추가.
  - `twin_drawing/server.py`: `Hub`에 `ros_ts` 타임스탬프를 추가해 ROS 2 브리지 활성 중(1초 이내)에는 USB 직접 읽기가 화면을 덮어쓰지 않도록 방지.

---

## 18. 공중 접근 구간 불필요한 펜 선 그려짐 및 `공중에서도 궤적 남기기` 체크박스 미작동

- **발생 시점**: Rust 제어기로 3D 큐브 드로잉 및 `공중에서도 궤적 남기기` 옵션 테스트 시
- **증상**:
  1. 홈 자세에서 큐브 시작점으로 공중 이동하는 구간에 원치 않는 파란 선이 그려짐.
  2. 반대로 `공중에서도 궤적 남기기` 체크박스를 켜도 공중 이동 시 궤적이 남지 않음.
- **원인**:
  1. `omx_rt_bridge_node.py`가 `pen != last_pen`일 때만 `/pen_down`을 발행해, 시작 직후 `APPROACH`/`LANDING`(`False → False`)에서 `/pen_down = False`가 발행되지 않아 `ros_bridge_node.py`의 `pen` 상태가 `None` 폴백으로 유지됨.
  2. `twin_drawing/web/drawing3d.js`의 `update()`에서 `else if (this.penSignal !== null)`이 `else if (this.alwaysDraw)`보다 먼저 평가되어 체크박스가 무시됨.
- **해결**:
  - `twin_drawing/ros_nodes/omx_rt_bridge_node.py`: 미션·홈 시작 시 즉시 `/pen_down = False`를 발행하고, 10 Hz 주기로 현재 `/pen_down` 상태를 재발행.
  - `twin_drawing/web/drawing3d.js`: `this.alwaysDraw` 분기를 `this.penSignal !== null`보다 앞으로 이동해 사용자 체크박스가 최우선 적용되도록 수정.

---

## 19. 실물 OMX-F `SetDataToDxl` 서비스 호출 시 전체 토크 강제 해제(팔 쓰러짐)

- **발생 시점**: 실물 모드(`mock_hardware:=false`)로 `T0→T1→T2→T3` 실행 시
- **증상**: `T1` 초기 동작 도중 `T3`가 켜지는 순간 6개 모터 토크가 모두 풀리며 팔이 툭 쓰러짐(`/dynamixel_hardware_interface/dxl_state` 확인 시 `comm_state: 0`, `dxl_hw_state: 0`, `torque_state: [false × 6]`).
- **원인**: ROBOTIS `dynamixel_hardware_interface`의 `Dynamixel::WriteItemBuf()`(`dynamixel.cpp:789-802`)가 `SetDataToDxl`로 항목을 쓸 때 RAM/EEPROM 구분 없이 무조건 `Torque Enable = OFF`를 먼저 전송하고 다시 켜지 않는 구조임.
- **해결**:
  - `twin_drawing/ros_nodes/omx_rt_bridge_node.py`: 로봇 동작 중 `SetDataToDxl` 런타임 호출을 완전 제거.
  - `rt_controller/src/controller.rs`, `rt_controller/src/daemon.rs`: 모터 토크를 유지한 채 250 Hz Rust 내부 PID/피드포워드 강성을 상태별로 Smoothstep 스케일링하는 토크 안전 소프트게인으로 전환.

---

## 20. 실물 원형 드로잉 찌그러짐(`joint4` 92.4° 물리 한계) 및 `joint1` 토크 미인가

- **발생 시점**: 실물 OMX-F로 동그라미 드로잉 테스트 시
- **증상**:
  1. 원의 위쪽(로봇 몸체 근접 구간)이 납작하게 찌그러짐. `/arm_controller/controller_state` 확인 결과 `joint1·2·3·5`는 `0.1°` 이내로 추종하나 `joint4(ID 14)`만 목표 `1.730 rad(99.1°)` 대비 `1.612 rad(92.4°)`에 고정됨.
  2. 이후 `joint1(ID 11)` 토크가 풀린 상태에서 동그라미가 X축 일직선으로만 그려짐.
- **원인**:
  1. 펜 끝 35 mm 돌출(`PEN_TIP_EXT_M = 0.035`) + 수직 `pitch = 90°` 조합에서 근접 구간 `joint4`가 `XL330` 실제 한계(`~92.4°`)를 초과함.
  2. `ID 11` 모터의 `Torque Enable`이 꺼진 상태로 구동되어 베이스 좌우 회전이 누락됨.
- **해결**:
  - `rt_controller/src/kinematics.rs`: 기본 펜 피치 각도를 `90° → 76°`(`DEFAULT_PEN_PITCH_RAD`)로, `JOINT_MAX[3]`을 `91°`로 조정해 전 작업 영역에서 `joint4`가 한계에 닿지 않도록 수정 (`joint4` 오차 `0.06°` 확인).
  - `T1` 재기동으로 `ID 11` 토크 정상 인가 확인.

---

## 21. 실물 이동 중 부들부들 진동 및 과도한 PID 하향 시 `omx_ai` 초기 자세 미완료

- **발생 시점**: 실물 OMX-F 드로잉·일반 이동 및 `omx_ai.launch.py`(리더+팔로워) 실행 시
- **증상**:
  1. 실물 팔이 움직이는 동안 지속적으로 부들부들 떨림.
  2. 떨림을 줄이려 모터 게인을 `P=700, I=80, D=400`으로 낮추자 `omx_ai.launch.py` 실행 시 2번 어깨가 목표 `-1.57 rad`까지 못 접히고 `-1.36 rad`에서 멈춰 `joint_trajectory_executor`가 끝나지 않아 리더 팔(`omx_l_leader_ai`)이 시작되지 않음.
- **원인**:
  1. `omx_f.ros2_control.xacro` 기본값(`Position P=1000, I=1000, D=1200`)의 I/D 게인이 과도하게 높아 진동이 증폭되었고, 10~50 Hz 궤적 덮어쓰기(preemption)가 모터 내부 `Profile Velocity(50 ms)`와 충돌함.
  2. `P=700, I=80`은 접힌 끝단 도달 허용 오차(`epsilon = 0.15 rad`)를 만족하기에 정적 유지력이 부족함.
- **해결**:
  - `rt_controller/src/daemon.rs`, `twin_drawing/ros_nodes/omx_rt_bridge_node.py`: 중간 덮어쓰기를 없애고 완성된 연속 스플라인+중력보상 전체 궤적을 1회 통째로(`FULLTRAJ`) 전송하도록 변경.
  - 컨테이너 `omx_f.ros2_control.xacro`: 균형값(`Position P=950, I=300, D=500`, `Profile=50/25`) 적용 및 `.bak` 백업.
  - `twin_drawing/studio_api.py`, `twin_drawing/web/terminal-panel.js`: 웹에서 **초기 순정 PID (`P1000·I1000·D1200`) ↔ 흔들림 개선 PID (`P950·I300·D500`)**를 원클릭 전환할 수 있는 버튼 추가.

---

## 새 트러블슈팅 기록 템플릿

```markdown
## N. 문제 제목

- **발생 시점**: 
- **증상**: 
- **원인**: 
- **해결**: 
```
