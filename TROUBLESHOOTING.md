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

## 새 트러블슈팅 기록 템플릿

```markdown
## N. 문제 제목

- **발생 시점**: 
- **증상**: 
- **원인**: 
- **해결**: 
```
