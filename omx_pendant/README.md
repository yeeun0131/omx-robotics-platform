# OMX Dr.Dart-Platform Teach Pendant (Phase 1)

두산 로보틱스 **Dr.Dart-Platform V3.8.0** 티칭펜던트 UI/UX를 벤치마킹해 **ROBOTIS OMX-F (5-DOF + Gripper)** 용으로 독립 구현한 웹/태블릿 티칭펜던트입니다. 기존 `/home/lye/OMX` 디지털트윈 파일은 수정하지 않습니다.

## 실행 (추가 설치 없음 · 오프라인 동작)

```bash
bash /home/lye/OMX/omx_pendant/run.sh          # 기본 0.0.0.0:8100 (태블릿 Wi-Fi 접속 가능)
bash /home/lye/OMX/omx_pendant/run.sh 8200     # 포트 변경
bash /home/lye/OMX/omx_pendant/run.sh 8100 --local-only  # 로컬 전용
```

- **PC 브라우저**: `http://localhost:8100`
- **태블릿 브라우저**: 터미널에 표시되는 `http://<PC_IP>:8100` 접속 후 *홈 화면에 추가(PWA)* 하면 주소창 없는 전용 기기 모드로 실행됩니다.

## Phase 1 구현 범위
1. **5-DOF 정밀 기구학 (`backend/kinematics.py`)**: URDF 치수 기반 FK/IK(해석적 시드 + 5×5 Newton-Raphson 보정), `DR_BASE` / `DR_TOOL` / `DR_USER` 좌표 변환, 다중 TCP 오프셋, 바닥 안전 보호(`lowest_point_mm`).
2. **상태 머신 & 듀얼 HAL (`backend/controller.py`, `backend/hardware_hal.py`)**: `SAFE_OFF`, `STANDBY`, `TEACHING`, `OPERATING`, `SAFE_STOP`, `EMERGENCY_STOP`, `100Hz` Quintic S-Curve 모션 루프, `220ms` Jog Watchdog 자동 정지, `Virtual` ↔ `Real(Docker ROS 2)` 전환, OpenRB-150 읽기 전용 직접 교시 동기화.
3. **Dr.Dart-Platform V3.8.0 UI + Three.js 3D URDF 뷰어 (`frontend/`)**:
   - `Home` (`Connected Robot` / `Module Launcher`)
   - `Jog Plus` (`Jog` 대형 `−`/`+` 패드 + `Left/Right Hand` / `Move` Global Pose CRUD / `Align` 원터치 정렬)
   - `Robot Parameters` (다중 TCP, `DR_USER` 좌표계 티칭, 바닥 안전 한계, `3PE`, 제조사 스킨 `Doosan / UR / Hyundai`, Smart Pendant 베젤 토글)
   - `Task Editor` / `Status (I/O)` / `Vision` / `Logs` (Phase 2~4 확장 기반 + 실시간 3D/모터/그리퍼 연동)
   - 태블릿 전용 **On-Screen 숫자 키패드**, **터치 길게 누름 안전 차단**, **`3PE` 양손 안전스위치**.

## 테스트 실행

```bash
python3 /home/lye/OMX/omx_pendant/tests/test_phase1.py
```
