# OMX Field Pendant (`pendant/`)

OMX 통합 자동화 플랫폼의 웹/태블릿 티칭펜던트 모듈입니다. 전체 아키텍처와 실행 안내는 상위 [README.md](../README.md)를 참고하세요.

## 실행
```bash
bash ../run.sh          # 루트 통합 실행 (기본 0.0.0.0:8100)
bash ./run.sh 8200      # 포트 지정 실행
```

## 테스트
```bash
python3 -m unittest discover -s tests -p "test_phase*.py" -v
```
