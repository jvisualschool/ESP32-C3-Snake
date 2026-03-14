# 보안 점검 (GitHub 푸시용)

## 점검 요약

- **비밀/키/토큰**: 저장소에 API 키, 비밀번호, 토큰, 인증서 파일 없음.
- **민감 파일 제외**: `.gitignore`에 `*secret*.h`, `config_local.h`, `.env*`, `*.pem`, `*.key`, `include/private.h`, `include/auth.h` 등 포함됨.
- **WiFi/BLE 자격증명**: 코드에 SSID/PSK 하드코딩 없음. BLE는 게임패드 스캔/연결만 사용.
- **sdkconfig**: 빌드 옵션만 포함, 평문 비밀/키 없음.
- **개인 경로/IP**: 소스에 `/Users/...`, 로컬 IP, 호스트명 하드코딩 없음.

## 권장 사항

1. **HID 로그**: `main.c`에서 BLE HID 리포트 수신 시마다 `ESP_LOGI(TAG, "HID dpad=...")` 가 호출됨. 공개 저장소에서 입력 로그 스팸을 줄이려면 해당 로그를 `ESP_LOGD`로 바꾸거나 `#ifdef DEBUG` 안에 두는 것을 권장함.
2. **NVS**: 최고 점수만 NVS에 저장됨. 개인 식별 정보 미포함.
3. **추가 비밀 사용 시**: 키/토큰은 반드시 `*secrets.h`, `config_local.h` 등 `.gitignore`에 등록된 파일에 두고, 코드에서는 `#include` 로만 참조할 것.

## 취약점 신고

이 프로젝트는 개인/교육용입니다. 보안 이슈가 있으면 저장소 이슈로 알려 주세요.
