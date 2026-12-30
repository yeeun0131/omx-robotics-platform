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

## 새 트러블슈팅 기록 템플릿

```markdown
## N. 문제 제목

- **발생 시점**: 
- **증상**: 
- **원인**: 
- **해결**: 
```
