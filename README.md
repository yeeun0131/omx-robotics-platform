# OMX Unified Robotics Automation Platform

> **ROBOTIS OMX-F (5-DOF + Gripper)** 를 위한 산업용 웹/태블릿 티칭펜던트 · 디지털 트윈 · 펜 드로잉 · 비전(Color / YOLO) · LeRobot ACT 모방학습 통합 플랫폼

상용 협동로봇(두산 로보틱스 `Dr.Dart-Platform / DRL`, 한화 `Rodi`, UR `PolyScope`, HD현대 `Hi6`, 뉴로메카 `Indy`, 레인보우 `RB`)의 실무 제어 환경과 프로그래밍 워크플로우를 벤치마킹해, 오픈소스 매니퓰레이터 **OMX-F** 위에서 **시뮬레이션부터 실물 자동화 실험까지 단일 서버(`:8100`)로 통합 구현**한 프로젝트입니다.

---

## 주요 기능

1. **멀티 제조사 웹/태블릿 티칭펜던트 (`pendant/`)**
   - **실무 태블릿 HMI**: 상단 화면 전환 스위처(`티칭 펜던트` · `디지털 트윈` · `펜 드로잉`), 우측 코너 대형 원형 `E-STOP`, 하단 장갑 터치 대응 속도/서보/3PE/정지 바, 온스크린 넘패드, 0.22s Jog Watchdog.
   - **기구학 & 모션 제어**: 5-DOF FK/IK, `movej`(관절 보간) · `movel`(2mm 직교 직선 보간 + 특이점/바닥 Z 안전 가드), `Base / User / Tool` 좌표계, 다중 TCP 관리.
   - **Task Editor & 멀티 제조사 IR**: 블록 트리 ↔ 스크립트 양방향 편집 (`Play / Pause / Stop / Step`, `IF/ELSE`, `REPEAT`, `Suppress`, 변수 워치) 및 Doosan DRL / Hanwha Rodi / URScript / Hyundai / Neuromeka / Rainbow 문법 실시간 변환.
2. **Digital I/O 시뮬레이터 (`pendant/backend/hal/`)**
   - `16ch DI / 16ch DO` + 플랜지 I/O(그리퍼), 사용자 신호 라벨 영속 저장, `set_digital_output`, `get_digital_input`, 비동기 타임아웃 분기 지원 `wait_digital_input`.
3. **Vision Studio — Color · 커스텀 YOLO · 4점 캘리브레이션 (`pendant/backend/vision/`)**
   - 순수 Python V4L2 USB 카메라 제어(자동/수동 노출, 게인, 밝기, 화이트밸런스) 및 오프라인 가상 테스트 장면.
   - 4점 평면 호모그래피 캘리브레이션 (`Pixel (u, v, θ) → Robot Task posx`).
   - 색상·형상 기반 `PASS/FAIL` 판정 및 커스텀 **YOLO (ONNX Runtime)** 검출기 전환 + 학습용 데이터셋 원클릭 촬영.
4. **LeRobot ACT 모방학습 & 원클릭 시스템 준비 (`pendant/backend/integrations/`, `hal/`)**
   - Cyclo Intelligence / LeRobot ACT 체크포인트(`run_policy`)를 티칭펜던트 프로그램 안에서 직접 호출하고, `E-STOP`과 안전 연동.
   - 상단 `🚀 시스템 준비` 버튼으로 Docker · Zenoh(`7447`) · Cyclo(`ROS_DOMAIN_ID=38`) · OMX-F 드라이버 자동 기동.
5. **디지털 트윈 & 펜 드로잉 (`twin_drawing/`, `rt_controller/`)**
   - Three.js 기반 OMX-L/OMX-F 실시간 3D 디지털 트윈, 3D 펜 궤적(Pen Trail), Rust 실시간 드로잉 컨트롤러(`rt_controller/`).

---

## 시스템 아키텍처

```text
OMX/
├── README.md                  # 프로젝트 문서
├── .gitignore                 # 캐시, 빌드 산출물, 대용량 이미지/모델 제외
├── run.sh                     # 통합 단일 실행 진입점 (http://localhost:8100)
│
├── pendant/                   # 티칭펜던트 & 통합 서버
│   ├── run.sh                 # .venv 자동 감지 실행기
│   ├── backend/
│   │   ├── core/              # server.py (HTTP/SSE), controller.py (100Hz FSM), program_runner.py
│   │   ├── motion/            # kinematics.py (5-DOF FK/IK), motion_planner.py, dialects.py
│   │   ├── hal/               # hardware_hal.py (Virtual/ROS2), io_manager.py, bringup_manager.py
│   │   ├── vision/            # camera.py (V4L2), vision.py (Homography), yolo_detector.py (ONNX)
│   │   └── integrations/      # policy_bridge.py (LeRobot ACT), twin_bridge.py (Studio 연동)
│   ├── frontend/              # 오프라인 웹/태블릿 UI (HTML/CSS/ES Modules + Three.js)
│   ├── data/                  # workcell.json, programs/*.json, dataset/images/
│   ├── models/                # 커스텀 YOLO .onnx 모델 저장 위치
│   └── tests/                 # 자동 단위·통합 테스트 (test_phase1~4.py, 34 tests)
│
├── twin_drawing/              # 디지털 트윈 & 펜 드로잉 모듈
│   ├── server.py, studio_api.py, dxl.py, ros_link.py, teleop.py
│   ├── ros_nodes/             # ROS 2 브리지, 펜 궤적, 도형 생성 노드
│   └── web/                   # 3D 디지털 트윈(index.html), 펜 드로잉(drawing.html), URDF/STL
│
├── rt_controller/             # Rust 100Hz 실시간 드로잉 컨트롤러
└── scripts/                   # ROS 2 설치 및 보조 실행 스크립트
```

---

## 빠른 실행

### 1. 통합 서버 실행 (PC + 태블릿 Wi-Fi 동시 접속)
```bash
bash ./run.sh            # 기본 0.0.0.0:8100
bash ./run.sh 8200       # 포트 변경
```
- PC 브라우저: `http://localhost:8100`
- 태블릿 브라우저(같은 Wi-Fi): 터미널에 출력되는 `http://<LAN_IP>:8100`
- 상단 좌측 토글에서 **`⚙ 티칭 펜던트` · `✦ 디지털 트윈` · `✎ 펜 드로잉`** 즉시 전환 가능

### 2. 자동 테스트 실행 (34개 단위·통합 테스트)
```bash
cd pendant
python3 -m unittest discover -s tests -p "test_phase*.py" -v
```

### 3. 선택 환경변수
- `OMX_ROS_DOMAIN_ID`: ROS 2 도메인 ID (기본값 `38`)
- `CYCLO_MODEL_ROOT`: LeRobot ACT 모델 체크포인트 루트 경로 (기본값 `~/cyclo_intelligence/docker/workspace/model/lerobot`)
