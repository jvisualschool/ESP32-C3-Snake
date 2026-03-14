# ESP32-C3 ST7789 Snake (BLE Gamepad)

ESP32-C3 + ST7789 240×320 TFT + BLE 게임패드로 동작하는 **스네이크 게임** ESP-IDF 프로젝트입니다.

---

## 목차

- [개요](#개요)
- [스크린샷](#스크린샷)
- [디렉터리 구조](#디렉터리-구조)
- [하드웨어](#하드웨어)
- [빌드 및 플래시](#빌드-및-플래시)
- [앱 상태 머신](#앱-상태-머신)
- [코드 구조 (개발자용)](#코드-구조-개발자용)
- [주요 상수 및 튜닝](#주요-상수-및-튜닝)
- [디스플레이 API](#디스플레이-api)
- [BLE HID 입력](#ble-hid-입력)
- [게임 로직 요약](#게임-로직-요약)
- [미리보기](#미리보기)
- [트러블슈팅](#트러블슈팅)
- [라이선스](#라이선스)

---

## 개요

- **플랫폼**: ESP-IDF 5.x, ESP32-C3 (RISC-V)
- **디스플레이**: ST7789 240×320 16bit RGB565, SPI
- **입력**: BLE HID 게임패드 (D-Pad + A/B), IINE L1161 등 Xbox Wireless Controller로 인식되는 패드
- **기능**: 스네이크 게임, 점수/레벨 HUD, 2×2 장애물(돌 덩어리), NVS 최고 기록 저장, 게임오버 시 플레이 타임 표시

---

## 스크린샷

| 게임 화면 | 기타 |
|-----------|------|
| ![게임 플레이](screenshot1.JPG) | ![연결/타이틀 등](screenshot2.png) |

*실기(ST7789 240×320)에서 촬영한 화면입니다.*

---

## 디렉터리 구조

```
95_ESP32_C3_ST7789_L1161_Snake/
├── README.md                 # 본 문서
├── preview.html               # 브라우저용 게임 미리보기 (240×320 캔버스)
└── idf_l1161_client/         # ESP-IDF 앱
    ├── CMakeLists.txt
    ├── main/
    │   ├── main.c             # BLE 클라이언트 + 상태 머신 + 스네이크 게임 전부
    │   ├── display.c          # ST7789 + SSD1306(OLED) 드라이버, 폰트, 도형/문자
    │   └── display.h          # LCD/OLED API, 색상 매크로
    └── build/                 # idf.py build 산출물
```

- **단일 태스크 구조**: `app_main()` 안에서 `while(1)` 게임 루프 + `vTaskDelay(5)` 로 약 200Hz 갱신. BLE는 NimBLE 호스트 태스크에서 콜백으로 `g_gp_dpad`, `g_gp_a`, `g_gp_b`, `g_gp_updated` 만 갱신.

---

## 하드웨어

| 항목 | 사양 |
|------|------|
| MCU | ESP32-C3 (QFN32, 4MB Flash) |
| LCD | ST7789 240×320 TFT, 16bit RGB565, SPI |
| OLED | SSD1306 72×40 (선택, 게임 중 점수/시간 등 표시용) |

### SPI 핀 (display.c)

| 신호 | GPIO |
|------|------|
| MOSI | 7 |
| SCK  | 4 |
| CS   | 10 |
| DC   | 9  |
| RST  | 8  |

### BLE

- **게임패드**: BLE HID (Service 0x1812), Report Characteristic 0x2A4D 구독.
- **L1161**: Appearance 964 (Gamepad) 로 스캔 필터링 가능. 다른 HID 게임패드는 appearance/이름 조건만 바꾸면 됨.

---

## 빌드 및 플래시

### 요구사항

- ESP-IDF 5.x (예: 5.5)
- Python 3.x
- 대상: `esp32c3`

### 환경 설정

```bash
# IDF 경로 설정 (예: macOS)
source $HOME/esp/esp-idf/export.sh
```

### 빌드

```bash
cd idf_l1161_client
idf.py set-target esp32c3   # 최초 1회
idf.py build
```

### 플래시 및 모니터

```bash
# 플래시 (포트는 환경에 맞게 변경)
idf.py -p /dev/cu.usbmodem101 flash

# 시리얼 모니터 (로그 확인)
idf.py -p /dev/cu.usbmodem101 monitor
```

### 한 번에 빌드+플래시

```bash
idf.py build flash
```

---

## 앱 상태 머신

`main.c` 내 `app_state_t` / `g_state`:

| 상태 | 설명 |
|------|------|
| `STATE_WAITING` | BLE 스캔 중. 타이틀 + "SCANNING" + 즐거운 뱀 애니. 연결되면 `STATE_CONNECTED`로. |
| `STATE_CONNECTED` | 패드 연결됨. "PRESS A TO START" + 하단 뱀→사과 애니. A 누르면 `STATE_GAME`. |
| `STATE_GAME` | 스네이크 플레이. 벽/몸/장애물 충돌 시 `STATE_GAME_OVER_ANIM`. |
| `STATE_GAME_OVER_ANIM` | 사망 연출(도트 폭발 → 꼬리 지우기). 끝나면 `STATE_GAME_OVER`. |
| `STATE_GAME_OVER` | GAME OVER + SCORE / TIME M:SS / BEST. A=재시작, B=대기 화면(`STATE_WAITING`). |

연결 끊김 시 어느 상태에서든 `STATE_WAITING`으로 돌아가며, **이미 연결된 경우** 연결 대기 화면은 건너뛰고 `STATE_CONNECTED`로 바로 전환하도록 되어 있음.

---

## 코드 구조 (개발자용)

### main.c 대략적 블록 순서

1. **BLE (NimBLE)**  
   - GAP 스캔 → HID 서비스(0x1812) + L1161 appearance(964) 필터  
   - 연결 → HID Report Characteristic 발견 → CCCD 구독  
   - 리포트 수신 시 `buf[12]`=D-Pad, `buf[13]`=A/B → `g_gp_dpad`, `g_gp_a`, `g_gp_b`, `g_gp_updated` 갱신  

2. **앱 상태 및 게임 루프**  
   - `app_main()`: NVS 초기화, `display_init()`, `screen_waiting()` 1회, NimBLE 초기화 후 `while(1)`  
   - 매 루프: `g_state`에 따라 위 상태별 처리 + `vTaskDelay(5)`  

3. **스네이크 게임**  
   - `snake[]`, `dir_x/dir_y`, `pending_dx/pending_dy`  
   - `snake_step_once()`: 입력 반영 → 머리 이동 → 벽/몸/장애물 충돌 → 과일 먹기 처리  
   - 방향 전환 시 다음 스텝을 바로 수행하도록 `last_step_ms` 만료시켜 반응성 확보  

4. **그리기**  
   - HUD: `draw_game_hud(score, level)` — SCORE / LEVEL 만 (시간 제거로 깜빡임 감소)  
   - 담장: `draw_fence()`  
   - 장애물: `draw_obstacle_block(gx, gy)` — 2×2 셀 거대한 돌 덩어리  
   - 뱀: `draw_snake_part()`  
   - 과일: `draw_apple()` / `draw_food()`  
   - 사망: `draw_explosion_fragments()` — 도트 파편만 (전체 백색 플래시 없음)  

5. **화면**  
   - `screen_waiting()`, `screen_connected()`, `screen_game_over()`, `screen_game_over_draw()`  
   - 게임오버 화면에 플레이 타임(`g_game_over_play_sec`) 표시  

### display.c / display.h

- **ST7789**: `esp_lcd` 패널 IO + `esp_lcd_new_panel_st7789`  
- **전원 켜기 전** `display_clear(C_BLACK)` 호출로 전체 백색 플래시 방지  
- `display_fill_rect`, `display_draw_char`, `display_draw_string`, `display_draw_string_center`, `display_draw_hline`  
- 타이틀용: `display_draw_title_center`, `display_draw_title_press_a`, `display_draw_string_center_hint`  
- 색: `display_swap()`, `display_hsv_to_rgb565()`, `C_BLACK` / `C_WHITE` 등  
- OLED(SSD1306): `oled_init`, `oled_update`, `oled_clear` (선택 사용)

---

## 주요 상수 및 튜닝

| 상수 | 위치 | 기본값 | 설명 |
|------|------|--------|------|
| `LCD_W`, `LCD_H` | display.h | 240, 320 | ST7789 해상도 |
| `CELL_SIZE` | main.c | 8 | 그리드 셀 픽셀 (30×36 셀) |
| `HUD_BAR_H` | main.c | 32 | 상단 HUD 높이 |
| `MAX_SNAKE_LEN` | main.c | 200 | 뱀 최대 길이 |
| `OBSTACLE_SIZE` | main.c | 2 | 장애물 1개가 차지하는 셀 (2×2) |
| `MAX_OBSTACLES` | main.c | 30 | 장애물 최대 개수 |
| `step_ms` 초기 | main.c | 140 | 게임 시작 시 스텝 간격(ms). 과일 2개마다 −4, 최소 60 |
| `DEATH_EXPLOSION_MS` | main.c | 405 | 사망 도트 폭발 연출 시간 |
| `DEATH_ERASE_MS` | main.c | 70 | 꼬리 한 마디 지우는 간격 |
| `SPARKLE_FRAMES` | main.c | 3 | 과일 먹은 뒤 반짝 이펙트 스텝 수 |

레벨은 `1 + g_fruits_eaten / 2` 로만 계산 (과일 2개마다 +1).  
장애물은 5점마다 1개 랜덤 스폰, 15점 이상에서 가운데 가로 벽(2×2 돌들) 1회 스폰.

---

## 디스플레이 API

- `display_init()` — SPI/LCD 초기화, 화면 켜기 전 검은색 클리어  
- `display_clear(color)`  
- `display_fill_rect(x, y, w, h, color)`  
- `display_draw_char(x, y, ch, fg, bg, scale)`  
- `display_draw_string(x, y, str, fg, bg, scale)`  
- `display_draw_string_center(y, str, fg, bg, scale)`  
- `display_draw_hline(y, x1, x2, color, thickness)`  
- `display_draw_title_center(y, str, fg, bg, scale)` — 5×7 타이틀용  
- `display_hsv_to_rgb565(h, s, v)`  
- `display_swap(rgb565)` — ST7789 바이트 오더용  

---

## BLE HID 입력

- **D-Pad** (`g_gp_dpad`): 1=UP, 3=RIGHT, 5=DOWN, 7=LEFT. 2, 4, 6, 8 등 호환 값도 처리.  
- **버튼** (`g_gp_a`, `g_gp_b`): 리포트 `buf[13]` bit0=A, bit1=B.  
- **반응성**: 매 프레임 `g_gp_dpad`를 읽어 `pending_dx/dy` 갱신. 방향이 바뀌면 다음 루프에서 바로 한 스텝 진행하도록 해서 턴 지연 최소화.

---

## 게임 로직 요약

- **충돌**: 벽(그리드 밖), 자기 몸, 장애물(2×2 블록) — `obstacle_contains(ox, oy, cx, cy)` 로 4칸 검사.  
- **과일**: 일반(+1점), 보너스(+3점), SLOW(점수+1, 속도 감소). 70/20/10% 비율.  
- **장애물**: 2×2 셀 단위. 스폰 시 4칸 모두 비어 있어야 함.  
- **사망 연출**: 전체 백색 없이, 검은 배경 + 담장 + 도트 폭발만 그린 뒤 꼬리 지우기 → 게임오버 화면.  
- **NVS**: 최고 점수 저장/로드, 게임오버 시 `g_game_over_play_sec` 으로 플레이 타임 표시.

---

## 미리보기

실기 없이 브라우저에서 화면/조작을 확인하려면:

```bash
# 프로젝트 루트에서
open preview.html
# 또는 브라우저로 preview.html 열기
```

- 240×320 캔버스, HUD(SCORE/LEVEL), 2×2 돌 장애물, 뱀/사과/담장 재현.  
- 방향키 이동, 스페이스 일시정지·재시작.

---

## 트러블슈팅

- **컨트롤 안 먹음**  
  - D-Pad 값이 1,3,5,7 이 아닌 패드는 `main.c` 내 `dpad == 2`, `dpad == 4` 등 분기 추가.  
  - 시리얼 로그에 `HID dpad=...` 출력되므로 실제 값을 확인해 매핑 추가.

- **전체 화면 백색**  
  - `display_init()` 에서 `display_clear(C_BLACK)` 를 `esp_lcd_panel_disp_on_off` **앞**에 두어 전원 켜질 때 플래시 방지되어 있음.  
  - 사망 연출은 백색 플래시 제거된 상태.

- **연결 대기만 반복**  
  - 게임패드 전원·페어링 상태 확인.  
  - L1161 이 아닌 패드는 `L1161_APPEARANCE_GAMEPAD`(964) 또는 스캔 필터 조건을 해당 패드에 맞게 수정.

- **빌드 경고**  
  - `prev_a`/`prev_b` 미사용, `draw_snake_all_red`/`draw_grid_dots` 미사용 등은 동작에는 영향 없음. 필요 시 제거하거나 사용처 추가.

---

## 라이선스

개인/실험용 프로젝트입니다. 참고·수정·재사용 자유.
