#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_random.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_store.h"
#include "services/gap/ble_svc_gap.h"

#include "display.h"

static const char *TAG = "GP";

// ==================== App state ====================

typedef enum {
    STATE_WAITING,        // BLE 패드 대기
    STATE_CONNECTED,      // 패드 연결됨, A로 시작 대기
    STATE_GAME,           // 스네이크 진행 중
    STATE_GAME_OVER_ANIM, // 게임 오버 직전 슬픈 뱀 애니메이션
    STATE_GAME_OVER       // 게임 오버 화면, A로 재시작
} app_state_t;

static volatile app_state_t g_state = STATE_WAITING;

// Gamepad input (BLE task -> main task)
static volatile uint8_t g_gp_dpad = 0;
static volatile bool g_gp_a = false;
static volatile bool g_gp_b = false;
static volatile bool g_gp_updated = false;
static volatile bool g_ble_connected = false;

// ==================== BLE (그대로 유지) ====================

#define L1161_APPEARANCE_GAMEPAD 964
#define UUID16_HID_SERVICE       0x1812
#define UUID16_HID_REPORT        0x2A4D
#define UUID16_HID_PROTOCOL_MODE 0x2A4E
#define UUID16_CCCD              0x2902

static uint8_t g_own_addr_type;
static ble_addr_t g_target_addr;
static bool g_have_target = false;
static uint16_t g_conn_handle = 0;

#define MAX_REPORT_CHRS 8
static struct { uint16_t handle; uint8_t last[64]; uint16_t last_len; } g_reports[MAX_REPORT_CHRS];
static int g_report_count = 0;

static void start_hid_discovery(uint16_t conn_handle);

static int find_or_create_report_slot(uint16_t handle) {
    for (int i = 0; i < g_report_count; i++)
        if (g_reports[i].handle == handle) return i;
    if (g_report_count < MAX_REPORT_CHRS) {
        int idx = g_report_count++;
        g_reports[idx].handle = handle;
        g_reports[idx].last_len = 0;
        return idx;
    }
    return -1;
}

static int cccd_write_cb(uint16_t ch, const struct ble_gatt_error *e,
                         struct ble_gatt_attr *a, void *arg) {
    (void)ch; (void)a; (void)arg;
    if (e->status != 0) ESP_LOGW(TAG, "CCCD fail=%d", e->status);
    return 0;
}

static void enable_notify(uint16_t ch, uint16_t cccd_h, uint16_t chr_h) {
    uint8_t v[2] = {0x01, 0x00};
    ble_gattc_write_flat(ch, cccd_h, v, 2, cccd_write_cb, (void*)(uintptr_t)chr_h);
}

static uint16_t g_notify_chr_handles[MAX_REPORT_CHRS];
static uint16_t g_notify_chr_end[MAX_REPORT_CHRS];
static int g_notify_chr_count = 0, g_notify_chr_idx = 0, g_subscribed = 0;

static void discover_next_dsc(uint16_t ch);
static int dsc_disc_seq_cb(uint16_t ch, const struct ble_gatt_error *e,
                           uint16_t cv, const struct ble_gatt_dsc *d, void *a) {
    (void)a;
    if (e->status == BLE_HS_EDONE || e->status != 0) {
        g_notify_chr_idx++; discover_next_dsc(ch); return 0;
    }
    if (d && ble_uuid_u16(&d->uuid.u) == UUID16_CCCD) {
        enable_notify(ch, d->handle, cv); g_subscribed++;
    }
    return 0;
}

static void discover_next_dsc(uint16_t ch) {
    if (g_notify_chr_idx >= g_notify_chr_count) {
        ESP_LOGI(TAG, "Ready! %d reports", g_subscribed); return;
    }
    int rc = ble_gattc_disc_all_dscs(ch, g_notify_chr_handles[g_notify_chr_idx],
                                     g_notify_chr_end[g_notify_chr_idx],
                                     dsc_disc_seq_cb, NULL);
    if (rc != 0) { g_notify_chr_idx++; discover_next_dsc(ch); }
}

static uint16_t g_proto_mode_handle = 0;
static int chr_disc_cb(uint16_t ch, const struct ble_gatt_error *e,
                       const struct ble_gatt_chr *c, void *a) {
    (void)a;
    if (e->status == BLE_HS_EDONE) {
        if (g_proto_mode_handle) {
            uint8_t m = 0x01;
            ble_gattc_write_no_rsp_flat(ch, g_proto_mode_handle, &m, 1);
        }
        g_notify_chr_idx = 0; g_subscribed = 0;
        discover_next_dsc(ch); return 0;
    }
    if (e->status != 0 || !c) return 0;
    uint16_t u = ble_uuid_u16(&c->uuid.u);
    if (u == UUID16_HID_PROTOCOL_MODE) g_proto_mode_handle = c->val_handle;
    if (u == UUID16_HID_REPORT && (c->properties & BLE_GATT_CHR_PROP_NOTIFY)
        && g_notify_chr_count < MAX_REPORT_CHRS) {
        g_notify_chr_handles[g_notify_chr_count] = c->val_handle;
        g_notify_chr_end[g_notify_chr_count] = c->val_handle + 10;
        g_notify_chr_count++;
    }
    return 0;
}

static int svc_disc_cb(uint16_t ch, const struct ble_gatt_error *e,
                       const struct ble_gatt_svc *s, void *a) {
    (void)a;
    if (e->status == BLE_HS_EDONE || e->status != 0 || !s) return 0;
    if (ble_uuid_u16(&s->uuid.u) == UUID16_HID_SERVICE) {
        g_notify_chr_count = 0; g_proto_mode_handle = 0;
        ble_gattc_disc_all_chrs(ch, s->start_handle, s->end_handle, chr_disc_cb, NULL);
    }
    return 0;
}

static void start_hid_discovery(uint16_t ch) {
    ble_gattc_disc_all_svcs(ch, svc_disc_cb, NULL);
}

static int gap_event_cb(struct ble_gap_event *event, void *arg) {
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            g_conn_handle = event->connect.conn_handle;
            g_report_count = 0;
            g_ble_connected = true;
            ESP_LOGI(TAG, "Connected");
            ble_gap_security_initiate(g_conn_handle);
            start_hid_discovery(g_conn_handle);
        } else {
            g_have_target = false;
            ble_gap_disc(g_own_addr_type, BLE_HS_FOREVER, NULL, gap_event_cb, NULL);
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGW(TAG, "Disconnected");
        g_have_target = false;
        g_ble_connected = false;
        ble_gap_disc(g_own_addr_type, BLE_HS_FOREVER, NULL, gap_event_cb, NULL);
        return 0;

    case BLE_GAP_EVENT_DISC: {
        struct ble_hs_adv_fields f;
        if (ble_hs_adv_parse_fields(&f, event->disc.data, event->disc.length_data) != 0)
            return 0;
        bool hid = false;
        for (int i = 0; i < f.num_uuids16; i++)
            if (ble_uuid_u16(&f.uuids16[i].u) == UUID16_HID_SERVICE) { hid = true; break; }
        /* 게임브릭 등 일부 HID 게임패드는 광고에 appearance를 넣지 않음. HID 서비스만 있으면 연결 시도 */
        bool appearance_ok = !f.appearance_is_present || (f.appearance == L1161_APPEARANCE_GAMEPAD);
        if (hid && appearance_ok && !g_have_target) {
            g_target_addr = event->disc.addr;
            g_have_target = true;
            ble_gap_disc_cancel();
            struct ble_gap_conn_params cp = {
                .scan_itvl=0x10,.scan_window=0x10,.itvl_min=0x18,.itvl_max=0x28,
                .latency=0,.supervision_timeout=400,.min_ce_len=0,.max_ce_len=0,
            };
            ble_gap_connect(g_own_addr_type, &g_target_addr, 30000, &cp, gap_event_cb, NULL);
        }
        return 0;
    }

    case BLE_GAP_EVENT_ENC_CHANGE:
    case BLE_GAP_EVENT_PASSKEY_ACTION:
        return 0;

    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        struct ble_gap_conn_desc d;
        ble_gap_conn_find(event->repeat_pairing.conn_handle, &d);
        ble_store_util_delete_peer(&d.peer_id_addr);
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }

    case BLE_GAP_EVENT_NOTIFY_RX: {
        uint16_t len = OS_MBUF_PKTLEN(event->notify_rx.om);
        uint8_t buf[64];
        if (len > sizeof(buf)) len = sizeof(buf);
        os_mbuf_copydata(event->notify_rx.om, 0, len, buf);

        uint16_t ah = event->notify_rx.attr_handle;
        int slot = find_or_create_report_slot(ah);
        if (slot >= 0) {
            if (g_reports[slot].last_len == len &&
                memcmp(g_reports[slot].last, buf, len) == 0) return 0;
            memcpy(g_reports[slot].last, buf, len);
            g_reports[slot].last_len = len;
        }

        if (len >= 16) {
            g_gp_dpad = buf[12];
            g_gp_a = (buf[13] & 0x01);
            g_gp_b = (buf[13] & 0x02);
            g_gp_updated = true;
            ESP_LOGD(TAG, "HID dpad=%u A=%d B=%d raw12=0x%02X raw13=0x%02X",
                     g_gp_dpad, g_gp_a ? 1 : 0, g_gp_b ? 1 : 0, buf[12], buf[13]);
        }
        return 0;
    }

    default: return 0;
    }
}

static void on_reset(int reason) { ESP_LOGE(TAG, "Reset=%d", reason); }

static void on_sync(void) {
    ble_hs_id_infer_auto(0, &g_own_addr_type);
    ble_store_clear();
    struct ble_gap_disc_params dp = {
        .itvl=0x10,.window=0x10,.filter_policy=BLE_HCI_SCAN_FILT_NO_WL,
        .limited=0,.passive=0,.filter_duplicates=1,
    };
    ble_gap_disc(g_own_addr_type, BLE_HS_FOREVER, &dp, gap_event_cb, NULL);
    ESP_LOGI(TAG, "Scanning...");
}

static void ble_host_task(void *p) {
    (void)p;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

// ==================== Snake 게임 로직 ====================

#define CELL_SIZE     8
#define HUD_BAR_H     32   /* 상단 스코어 영역 (라벨 8 + 여백 3 + 숫자 16 + 여유) */
#define GRID_OFFSET_Y  HUD_BAR_H
#define GRID_COLS     (LCD_W / CELL_SIZE)
#define GRID_ROWS     ((LCD_H - GRID_OFFSET_Y) / CELL_SIZE)  /* 36 */
#define MAX_SNAKE_LEN 200

typedef struct {
    int x;
    int y;
} cell_t;

static cell_t snake[MAX_SNAKE_LEN];
static int    snake_len = 0;
static int    dir_x = 1, dir_y = 0;       // 현재 진행 방향
static int    pending_dx = 1, pending_dy = 0; // 입력으로 바뀔 예정 방향
static int    food_x = 10, food_y = 10;
typedef enum { FOOD_NORMAL, FOOD_BONUS, FOOD_SLOW } food_type_t;
static food_type_t food_type = FOOD_NORMAL;
static int    score = 0;
static int    g_fruits_eaten = 0;  /* 레벨업: 과일 2개마다 */
static int    g_last_delivered_score = -1;
static int    g_last_delivered_elapsed_sec = -1;
static uint32_t step_ms = 140;
static uint8_t g_levelup_flash = 0;   /* 1=다음 프레임 흰 플래시, 2=다음 프레임 복구 */
static int    g_hiscore = 0;           /* NVS에서 로드한 최고 기록 */
static bool   g_new_record = false;   /* 이번 게임에서 신기록 달성 */
static uint32_t last_step_ms = 0;
static uint32_t g_game_start_ms = 0;
static uint32_t g_game_over_anim_start_ms = 0;
static int s_death_phase = 0;         /* -1=폭발, 0=빨간 뱀, 1=꼬리 지우기 */
static int s_death_erase_idx = -1;
static uint32_t s_death_last_step_ms = 0;
static cell_t g_last_tail = {-1, -1};
static int g_death_gx = 0, g_death_gy = 0;  /* 사망 충돌 셀 (폭발 위치) */
static int g_game_over_play_sec = 0;        /* 게임오버 화면에 표시할 플레이 시간(초) */

static int g_sparkle_count = 0;
static int g_sparkle_gx = 0, g_sparkle_gy = 0;
static int g_sparkle_just_ended = 0;  /* 반짝 끝난 다음 스텝에 3x3 영역 다시 그리기 */

// 장애물: 2x2 셀 = 거대한 돌 덩어리
#define OBSTACLE_SIZE  2
#define MAX_OBSTACLES  30
static cell_t obstacles[MAX_OBSTACLES];  /* 각 (x,y)는 2x2 블록의 좌상단 */
static int    obstacle_count = 0;

static inline int obstacle_contains(int ox, int oy, int cx, int cy) {
    return (cx >= ox && cx <= ox + OBSTACLE_SIZE - 1 && cy >= oy && cy <= oy + OBSTACLE_SIZE - 1);
}
static bool   g_wall_spawned = false;  /* 난이도 올라가면 벽(가로 장애물) 한 번 등장 */
static int    g_hud_need_full_redraw = 0;  /* snake_reset 시 1 → 다음 draw_game_hud에서 바 전체 재그리기 */
static bool   g_eye_closed = false;

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void snake_draw_scene(void);
static void draw_cell(int gx, int gy, uint16_t color);

#define DEATH_EXPLOSION_MS  405   /* 폭발+번쩍 연출 시간 (5프레임 연장) */
#define DEATH_RED_MS        400
#define DEATH_ERASE_MS      70
#define SPARKLE_FRAMES      3     /* 과일 반짝 유지 스텝 수 */

/* 폭발: 도트로 부서지는 효과 (중심에서 사방으로 1픽셀 도트) */
static void draw_explosion_fragments(int gx, int gy, int full)
{
    int cx = gx * CELL_SIZE + CELL_SIZE / 2;
    int cy = gy * CELL_SIZE + GRID_OFFSET_Y + CELL_SIZE / 2;
    uint16_t white = C_WHITE;
    uint16_t yellow = display_swap(0xFFE0);
    uint16_t orange = display_swap(0xFD20);
    /* 8방향 + 대각 + 더 먼 도트들 (픽셀 단위) */
    static const int8_t dx[] = { 0, 4, 0,-4, 3, 3,-3,-3, 0, 6, 0,-6, 4,-4, 4,-4, 2, 5,-2,-5 };
    static const int8_t dy[] = { 4, 0,-4, 0, 3,-3, 3,-3, 6, 0,-6, 0, 4, 4,-4,-4, 5,-2,-5, 2 };
    int n = full ? 20 : 12;
    for (int i = 0; i < n; i++) {
        int px = cx + (int)dx[i];
        int py = cy + (int)dy[i];
        uint16_t c = (i % 3 == 0) ? white : ((i % 3 == 1) ? yellow : orange);
        display_fill_rect(px, py, 1, 1, c);
    }
}

/* 사망 연출: 전체 뱀을 빨간색으로 그림 */
static void draw_snake_all_red(void)
{
    uint16_t red = display_swap(0xF800);
    for (int i = 0; i < snake_len; i++)
        draw_cell(snake[i].x, snake[i].y, red);
}

/* 화면 가장자리 2픽셀 굵기 회색 담장 (게임 영역만, HUD 아래부터) */
static void draw_fence(void)
{
    uint16_t gray = display_swap(0x7BEF);
    display_fill_rect(0, GRID_OFFSET_Y, LCD_W, 2, gray);                    /* 상단 */
    display_fill_rect(0, LCD_H - 2, LCD_W, 2, gray);                         /* 하단 */
    display_fill_rect(0, GRID_OFFSET_Y, 2, LCD_H - GRID_OFFSET_Y, gray);    /* 좌측 */
    display_fill_rect(LCD_W - 2, GRID_OFFSET_Y, 2, LCD_H - GRID_OFFSET_Y, gray); /* 우측 */
}

/* 과일 스폰: 초반엔 가운데(쉬운 자리), 점수 올라가면 벽에 가깝게 */
static void snake_spawn_food(void)
{
    /* 초반 마진: 점수 0→마진 5, 점수 올라가면 줄어듦 (약 20점에 마진 0) */
    int margin = 5 - (score / 4);
    if (margin < 0) margin = 0;

    int x_min, x_max, y_min, y_max;
    if (margin > 0) {
        x_min = margin;
        x_max = GRID_COLS - 1 - margin;
        y_min = margin;
        y_max = GRID_ROWS - 1 - margin;
        /* 초반엔 80% 확률로 더 안쪽(중앙)에 스폰 */
        if (margin >= 2 && (esp_random() % 100) < 80) {
            int inner = margin / 2;
            x_min = inner;
            x_max = GRID_COLS - 1 - inner;
            y_min = inner;
            y_max = GRID_ROWS - 1 - inner;
        }
    } else {
        /* 뒤로 갈수록 벽에 가깝게: 50% 확률로 가장자리 2칸 이내 */
        if (score >= 10 && (esp_random() % 100) < 50) {
            uint32_t r = esp_random() % 4;
            if (r == 0) { x_min = 0; x_max = 2; y_min = 0; y_max = GRID_ROWS - 1; }
            else if (r == 1) { x_min = GRID_COLS - 3; x_max = GRID_COLS - 1; y_min = 0; y_max = GRID_ROWS - 1; }
            else if (r == 2) { x_min = 0; x_max = GRID_COLS - 1; y_min = 0; y_max = 2; }
            else { x_min = 0; x_max = GRID_COLS - 1; y_min = GRID_ROWS - 3; y_max = GRID_ROWS - 1; }
        } else {
            x_min = 0;
            x_max = GRID_COLS - 1;
            y_min = 0;
            y_max = GRID_ROWS - 1;
        }
    }

    int w = x_max - x_min + 1;
    int h = y_max - y_min + 1;
    int max_attempts = 50;
    while (max_attempts-- > 0) {
        food_x = x_min + (esp_random() % w);
        food_y = y_min + (esp_random() % h);
        bool conflict = false;
        for (int i = 0; i < snake_len; i++) {
            if (snake[i].x == food_x && snake[i].y == food_y) { conflict = true; break; }
        }
        for (int i = 0; i < obstacle_count; i++) {
            if (obstacle_contains(obstacles[i].x, obstacles[i].y, food_x, food_y)) { conflict = true; break; }
        }
        if (!conflict) break;
    }
    /* 폴백: 전체 그리드에서 랜덤 */
    if (max_attempts <= 0) {
        while (1) {
            food_x = esp_random() % GRID_COLS;
            food_y = (esp_random() / GRID_COLS) % GRID_ROWS;
            bool conflict = false;
            for (int i = 0; i < snake_len; i++)
                if (snake[i].x == food_x && snake[i].y == food_y) { conflict = true; break; }
            for (int i = 0; i < obstacle_count; i++)
                if (obstacle_contains(obstacles[i].x, obstacles[i].y, food_x, food_y)) { conflict = true; break; }
            if (!conflict) break;
        }
    }

    /* 70% 일반(초록), 20% 보너스(노랑), 10% 속도감소(파랑) */
    uint32_t r = esp_random() % 100;
    if (r < 70) food_type = FOOD_NORMAL;
    else if (r < 90) food_type = FOOD_BONUS;
    else food_type = FOOD_SLOW;
}

static void draw_obstacle_block(int gx, int gy);
static void draw_snake_part(int gx, int gy, int idx);
static void draw_apple(int gx, int gy);

/* 난이도 올라가면 벽(가로 장애물) 한 번 등장 — 2x2 돌 덩어리들 */
static void try_spawn_wall(void)
{
    if (g_wall_spawned || obstacle_count + 4 > MAX_OBSTACLES) return;
    if (score < 15) return;

    g_wall_spawned = true;
    int mid_y = GRID_ROWS / 2;
    if (mid_y + 1 >= GRID_ROWS) return;
    for (int x = 4; x < GRID_COLS - 5 && obstacle_count < MAX_OBSTACLES; x += 2) {
        bool conflict = false;
        for (int dy = 0; dy < OBSTACLE_SIZE && !conflict; dy++)
            for (int dx = 0; dx < OBSTACLE_SIZE && !conflict; dx++) {
                int cx = x + dx, cy = mid_y + dy;
                for (int i = 0; i < snake_len; i++)
                    if (snake[i].x == cx && snake[i].y == cy) { conflict = true; break; }
                if (cx == food_x && cy == food_y) conflict = true;
                for (int i = 0; i < obstacle_count; i++)
                    if (obstacle_contains(obstacles[i].x, obstacles[i].y, cx, cy)) { conflict = true; break; }
            }
        if (!conflict) {
            obstacles[obstacle_count++] = (cell_t){ x, mid_y };
            draw_obstacle_block(x, mid_y);
        }
    }
}

static void snake_reset(void)
{
    score = 0;
    step_ms = 140;
    snake_len = 4;
    int start_x = GRID_COLS / 2;
    int start_y = GRID_ROWS / 2;
    for (int i = 0; i < snake_len; i++) {
        snake[i].x = start_x - i;
        snake[i].y = start_y;
    }
    dir_x = 1; dir_y = 0;
    pending_dx = 1; pending_dy = 0;
    g_last_delivered_score = -1;
    g_last_delivered_elapsed_sec = -1;
    g_last_tail.x = -1;
    g_new_record = false;
    g_fruits_eaten = 0;
    g_sparkle_count = 0;
    g_sparkle_just_ended = 0;
    obstacle_count = 0;
    g_wall_spawned = false;
    snake_spawn_food();
    last_step_ms = now_ms();
    g_game_start_ms = last_step_ms;
    display_clear(C_BLACK);
    g_hud_need_full_redraw = 1;  /* 다음 draw_game_hud에서 HUD 바 전체 다시 그림 */
    draw_fence();
    snake_draw_scene();
    oled_clear();
    oled_update(score, 0);
}

static void draw_cell(int gx, int gy, uint16_t color)
{
    int px = gx * CELL_SIZE;
    int py = gy * CELL_SIZE + GRID_OFFSET_Y;
    display_fill_rect(px, py, CELL_SIZE, CELL_SIZE, color);
}

/* 빈 칸에만 30% 밝기 작은 도트 — 위치 파악용, 눈에 거슬리지 않게 */
static void draw_grid_dots(void)
{
    uint16_t dot_col = display_hsv_to_rgb565(0, 0, 77);  /* 30% 밝기 */
    for (int gy = 0; gy < GRID_ROWS; gy++) {
        for (int gx = 0; gx < GRID_COLS; gx++) {
            int occupied = 0;
            if (food_x == gx && food_y == gy) occupied = 1;
            for (int i = 0; i < snake_len && !occupied; i++)
                if (snake[i].x == gx && snake[i].y == gy) occupied = 1;
            for (int i = 0; i < obstacle_count && !occupied; i++)
                if (obstacle_contains(obstacles[i].x, obstacles[i].y, gx, gy)) occupied = 1;
            if (occupied) continue;
            int px = gx * CELL_SIZE + (CELL_SIZE / 2);  /* 셀 중심 1픽셀 */
            int py = gy * CELL_SIZE + GRID_OFFSET_Y + (CELL_SIZE / 2);
            display_fill_rect(px, py, 1, 1, dot_col);
        }
    }
}

/* 장애물: 2x2 셀 = 거대한 돌 덩어리 (16x16px), 둥근 블롭 + 그림자/하이라이트 */
static void draw_obstacle_block(int gx, int gy)
{
    int px = gx * CELL_SIZE;
    int py = gy * CELL_SIZE + GRID_OFFSET_Y;
    int size = OBSTACLE_SIZE * CELL_SIZE;  /* 16 */
    uint16_t dark   = display_swap(0x3186);
    uint16_t mid    = display_swap(0x4A49);
    uint16_t shadow = display_swap(0x2104);
    /* 16x16 둥근 돌 덩어리 마스크 */
    static const uint16_t blob16[16] = {
        0x07E0, 0x0FF0, 0x1FF8, 0x3FFC, 0x3FFC, 0x7FFE, 0x7FFE, 0x7FFE,
        0x7FFE, 0x7FFE, 0x3FFC, 0x3FFC, 0x1FF8, 0x0FF0, 0x07E0, 0x0180
    };
    for (int row = 0; row < size; row++) {
        uint16_t bits = blob16[row];
        for (int col = 0; col < size; col++) {
            if (bits & (1 << (size - 1 - col))) {
                uint16_t c = dark;
                if (row >= 2 && row <= 6 && col >= 4 && col <= 10) c = mid;
                if (row >= 10 && col >= 10) c = shadow;
                display_fill_rect(px + col, py + row, 1, 1, c);
            }
        }
    }
}

/* 과일 먹었을 때 와이파이처럼 퍼지는 점들 (과일 위치 중심으로 원형 퍼짐) */
static void draw_eat_wifi_spread(int gx, int gy)
{
    int px = gx * CELL_SIZE;
    int py = gy * CELL_SIZE + GRID_OFFSET_Y;
    uint16_t white = C_WHITE;
    uint16_t yellow = display_swap(0xFFE0);
    int cx = px + 4, cy = py + 4;  /* 셀 중심 */
    /* 1링: 상하좌우 (반지름 2) */
    display_fill_rect(cx - 1, cy - 2, 2, 2, white);
    display_fill_rect(cx - 1, cy + 1, 2, 2, white);
    display_fill_rect(cx - 2, cy - 1, 2, 2, white);
    display_fill_rect(cx + 1, cy - 1, 2, 2, white);
    /* 2링: 대각선 (반지름 ~3) */
    display_fill_rect(px + 0, py + 0, 2, 2, yellow);
    display_fill_rect(px + 6, py + 0, 2, 2, yellow);
    display_fill_rect(px + 0, py + 6, 2, 2, yellow);
    display_fill_rect(px + 6, py + 6, 2, 2, yellow);
    /* 3링: 인접 셀까지 퍼짐 (반지름 4~6) — 위아래좌우 */
    display_fill_rect(cx - 1, py - 2, 2, 2, white);
    display_fill_rect(cx - 1, py + 8, 2, 2, white);
    display_fill_rect(px - 2, cy - 1, 2, 2, white);
    display_fill_rect(px + 8, cy - 1, 2, 2, white);
    /* 대각 방향 퍼짐 */
    display_fill_rect(px - 2, py + 2, 2, 2, yellow);
    display_fill_rect(px + 8, py + 2, 2, 2, yellow);
    display_fill_rect(px - 2, py + 4, 2, 2, yellow);
    display_fill_rect(px + 8, py + 4, 2, 2, yellow);
}

/* 한 셀만 다시 그리기 (반짝 자국 지울 때) */
static void redraw_cell(int gx, int gy)
{
    draw_cell(gx, gy, C_BLACK);
    for (int i = 0; i < obstacle_count; i++)
        if (obstacle_contains(obstacles[i].x, obstacles[i].y, gx, gy)) {
            draw_obstacle_block(obstacles[i].x, obstacles[i].y);
            break;
        }
    for (int i = 0; i < snake_len; i++)
        if (snake[i].x == gx && snake[i].y == gy) {
            draw_snake_part(gx, gy, i);
            break;
        }
    if (food_x == gx && food_y == gy)
        draw_apple(gx, gy);
}

static void redraw_cells_around(int gx, int gy)
{
    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++) {
            int nx = gx + dx, ny = gy + dy;
            if (nx >= 0 && nx < GRID_COLS && ny >= 0 && ny < GRID_ROWS)
                redraw_cell(nx, ny);
        }
}

/* 먹이 종류별 색: 일반=초록, 보너스=노랑(깜빡임), 속도감소=파랑 */
static void draw_food(int gx, int gy, food_type_t type, uint32_t tick_ms)
{
    int px = gx * CELL_SIZE;
    int py = gy * CELL_SIZE + GRID_OFFSET_Y;
    uint16_t main_c, stem_c;
    switch (type) {
    case FOOD_NORMAL:
        main_c = display_swap(0x07E0);  /* 초록 */
        stem_c = display_swap(0x03E0);
        break;
    case FOOD_BONUS:
        main_c = (tick_ms / 200) % 2 ? display_swap(0xFFE0) : display_swap(0x8C00); /* 노랑 깜빡 */
        stem_c = display_swap(0x07E0);
        break;
    case FOOD_SLOW:
        main_c = display_swap(0x001F);   /* 파랑 */
        stem_c = display_swap(0x7BFF);
        break;
    default:
        main_c = display_swap(0x07E0);
        stem_c = display_swap(0x07E0);
        break;
    }
    display_fill_rect(px + 1, py + 2, 6, 5, main_c);
    display_fill_rect(px + 3, py + 0, 2, 2, stem_c);
    display_fill_rect(px + 2, py + 3, 1, 1, C_WHITE);
}

static void draw_apple(int gx, int gy)
{
    draw_food(gx, gy, food_type, now_ms());
}

/* 머리(밝은 초록) ~ 꼬리(어두운 초록) 그라데이션 색 */
static uint16_t snake_segment_color(int idx)
{
    if (idx <= 0) return display_swap(0x07E0);  /* 머리 */
    const uint16_t shades[] = {
        display_swap(0x06E0), display_swap(0x05C0),
        display_swap(0x04A0), display_swap(0x0380), display_swap(0x0260)
    };
    int n = snake_len > 1 ? snake_len - 1 : 1;
    int s = (idx * 5) / n;
    if (s >= 5) s = 4;
    return shades[s];
}

static void draw_snake_part(int gx, int gy, int idx)
{
    int px = gx * CELL_SIZE;
    int py = gy * CELL_SIZE + GRID_OFFSET_Y;
    uint16_t head_col = display_swap(0x07E0);
    uint16_t body_col = snake_segment_color(idx);

    // 마디 크기 결정 (꼬리로 갈수록 가늘어짐)
    int size = 8 - (idx * 6 / (snake_len > 1 ? (snake_len - 1) : 1));
    if (size < 2) size = 2;
    int offset = (8 - size) / 2;

    // 배경 지우기
    display_fill_rect(px, py, 8, 8, C_BLACK);

    if (idx == 0) {
        // 머리: 눈 그리기
        display_fill_rect(px, py, 8, 8, head_col);
        if (!g_eye_closed) {
            /* 눈을 가장자리에서 안쪽으로 (1픽셀씩 안으로) */
            int ex1, ey1, ex2, ey2;
            if (dir_x == 1)      { ex1=4; ey1=3; ex2=4; ey2=4; }   /* 오른쪽: x 5→4, y 2,5→3,4 */
            else if (dir_x == -1){ ex1=3; ey1=3; ex2=3; ey2=4; }   /* 왼쪽: x 2→3 */
            else if (dir_y == 1) { ex1=3; ey1=4; ex2=4; ey2=4; }   /* 아래: y 5→4 */
            else                 { ex1=3; ey1=3; ex2=4; ey2=3; }   /* 위: y 2→3, x 2,5→3,4 */
            display_fill_rect(px + ex1, py + ey1, 2, 2, C_WHITE);
            display_fill_rect(px + ex2, py + ey2, 2, 2, C_WHITE);
            display_fill_rect(px + ex1 + 1, py + ey1 + 1, 1, 1, C_BLACK);
            display_fill_rect(px + ex2 + 1, py + ey2 + 1, 1, 1, C_BLACK);
        }
    } else {
        // 몸통: 사각형을 그리고 이전 마디와 연결하여 끊김 방지
        display_fill_rect(px + offset, py + offset, size, size, body_col);
        
        // 이전 마디 방향으로 살을 붙여 연결 (Ribbon effect)
        int pgx = snake[idx-1].x;
        int pgy = snake[idx-1].y;
        
        if (pgx > gx) { // 이전 마디가 오른쪽
            display_fill_rect(px + offset + size, py + offset, 8 - (offset + size), size, body_col);
        } else if (pgx < gx) { // 왼쪽
            display_fill_rect(px, py + offset, offset, size, body_col);
        } else if (pgy > gy) { // 아래쪽
            display_fill_rect(px + offset, py + offset + size, size, 8 - (offset + size), body_col);
        } else if (pgy < gy) { // 위쪽
            display_fill_rect(px + offset, py, size, offset, body_col);
        }
    }
}

static void snake_draw_scene(void)
{
    for (int i = 0; i < obstacle_count; i++) {
        draw_obstacle_block(obstacles[i].x, obstacles[i].y);
    }
    draw_apple(food_x, food_y);
    for (int i = 0; i < snake_len; i++) {
        draw_snake_part(snake[i].x, snake[i].y, i);
    }

    /* 상단 HUD는 메인 루프에서 draw_game_hud()로 그림 */
}

/* 게임 상단 HUD: 점수(좌) + 레벨(가운데). 시간 제거로 깜빡임 방지 */
#define HUD_LABEL_TOP  4
#define HUD_VALUE_TOP  (HUD_LABEL_TOP + 8 + 3)
#define HUD_VALUE_SCALE 2
#define HUD_SCORE_VAL_W  64
#define HUD_LEVEL_VAL_W  32

static void draw_game_hud(int sc, int level)
{
    static int last_sc = -1;
    static int last_level = -1;
    if (g_hud_need_full_redraw) {
        last_sc = -1;
        last_level = -1;
        g_hud_need_full_redraw = 0;
    }
    if (last_sc == sc && last_level == level)
        return;

    uint16_t bar   = display_hsv_to_rgb565(220, 180, 50);
    uint16_t num   = display_swap(0xFFFF);
    uint16_t label = display_hsv_to_rgb565(220, 80, 180);
    uint16_t line  = display_hsv_to_rgb565(120, 150, 120);

    if (last_sc < 0) {
        display_fill_rect(0, 0, LCD_W, HUD_BAR_H, bar);
        display_draw_hline(HUD_BAR_H - 1, 0, LCD_W, line, 1);
        display_draw_string(6, HUD_LABEL_TOP, "SCORE", label, bar, 1);
        display_draw_string((LCD_W - 5*8 - 3 - HUD_LEVEL_VAL_W) / 2, HUD_LABEL_TOP, "LEVEL", label, bar, 1);
    } else {
        display_fill_rect(6, HUD_VALUE_TOP, HUD_SCORE_VAL_W, 8 * HUD_VALUE_SCALE, bar);
        display_fill_rect((LCD_W - HUD_LEVEL_VAL_W) / 2, HUD_VALUE_TOP, HUD_LEVEL_VAL_W, 8 * HUD_VALUE_SCALE, bar);
    }

    char buf[24];
    snprintf(buf, sizeof(buf), "%d", sc);
    display_draw_string(6, HUD_VALUE_TOP, buf, num, bar, HUD_VALUE_SCALE);

    snprintf(buf, sizeof(buf), "%d", level);
    int level_val_w = (int)strlen(buf) * 8 * HUD_VALUE_SCALE;
    int level_x = (LCD_W - level_val_w) / 2;
    if (level_x < 0) level_x = 0;
    display_draw_string(level_x, HUD_VALUE_TOP, buf, num, bar, HUD_VALUE_SCALE);

    last_sc = sc;
    last_level = level;
}

static bool snake_step_once(void)
{
    // 방향 업데이트(역방향 금지)
    if (pending_dx != -dir_x || pending_dy != -dir_y) {
        dir_x = pending_dx;
        dir_y = pending_dy;
    }

    cell_t new_head = snake[0];
    new_head.x += dir_x;
    new_head.y += dir_y;

    // 벽 충돌
    if (new_head.x < 0 || new_head.x >= GRID_COLS ||
        new_head.y < 0 || new_head.y >= GRID_ROWS) {
        g_death_gx = new_head.x < 0 ? 0 : (new_head.x >= GRID_COLS ? GRID_COLS - 1 : new_head.x);
        g_death_gy = new_head.y < 0 ? 0 : (new_head.y >= GRID_ROWS ? GRID_ROWS - 1 : new_head.y);
        return false;
    }

    // 장애물 충돌 (2x2 블록)
    for (int i = 0; i < obstacle_count; i++) {
        if (obstacle_contains(obstacles[i].x, obstacles[i].y, new_head.x, new_head.y)) {
            g_death_gx = new_head.x;
            g_death_gy = new_head.y;
            return false;
        }
    }

    // 자기 몸 충돌
    for (int i = 0; i < snake_len; i++) {
        if (snake[i].x == new_head.x && snake[i].y == new_head.y) {
            g_death_gx = new_head.x;
            g_death_gy = new_head.y;
            return false;
        }
    }

    // 몸 이동
    // 몸 이동 전 꼬리 위치 저장
    cell_t old_tail = snake[snake_len - 1];

    if (snake_len < MAX_SNAKE_LEN) {
        for (int i = snake_len; i > 0; i--) {
            snake[i] = snake[i - 1];
        }
    } else {
        for (int i = snake_len - 1; i > 0; i--) {
            snake[i] = snake[i - 1];
        }
    }
    snake[0] = new_head;

    // 과일 먹음 — 과일 1개당 뱀 길이 +1만 적용
    bool ate = false;
    if (new_head.x == food_x && new_head.y == food_y) {
        if (snake_len < MAX_SNAKE_LEN) snake_len++;  /* 1마디만 증가 */
        g_fruits_eaten++;
        switch (food_type) {
        case FOOD_NORMAL:
            score++;
            break;
        case FOOD_BONUS:
            score += 3;
            break;
        case FOOD_SLOW:
            score++;
            if (step_ms < 200) step_ms += 20;  /* 속도 감소 */
            break;
        default:
            score++;
            break;
        }
        /* 레벨업: 과일 2개 먹을 때마다 (SLOW 제외) */
        if (food_type != FOOD_SLOW && g_fruits_eaten % 2 == 0 && g_fruits_eaten > 0 && step_ms > 60) {
            step_ms -= 4;
            g_levelup_flash = 1;
        }
        snake_spawn_food();
        try_spawn_wall();  /* 15점 이상이면 가운데 벽(장애물 라인) 한 번 등장 */
        ate = true;
        g_sparkle_count = SPARKLE_FRAMES;
        g_sparkle_gx = new_head.x;
        g_sparkle_gy = new_head.y;

        // 점수가 5의 배수일 때마다 2x2 돌 덩어리 추가
        if (score % 5 == 0 && obstacle_count < MAX_OBSTACLES) {
            for (int attempt = 0; attempt < 80; attempt++) {
                int ox = esp_random() % (GRID_COLS - OBSTACLE_SIZE + 1);
                int oy = esp_random() % (GRID_ROWS - OBSTACLE_SIZE + 1);
                bool hit = false;
                for (int dy = 0; dy < OBSTACLE_SIZE && !hit; dy++)
                    for (int dx = 0; dx < OBSTACLE_SIZE && !hit; dx++) {
                        int cx = ox + dx, cy = oy + dy;
                        if (cx == food_x && cy == food_y) hit = true;
                        for (int i = 0; i < snake_len; i++)
                            if (snake[i].x == cx && snake[i].y == cy) hit = true;
                        for (int i = 0; i < obstacle_count; i++)
                            if (obstacle_contains(obstacles[i].x, obstacles[i].y, cx, cy)) hit = true;
                    }
                if (!hit) {
                    obstacles[obstacle_count++] = (cell_t){ ox, oy };
                    draw_obstacle_block(ox, oy);
                    break;
                }
            }
        }
    }

    // 눈 깜박임 계산
    static uint32_t last_blink = 0;
    uint32_t now = now_ms();
    if (now - last_blink > 3000) {
        g_eye_closed = true;
        if (now - last_blink > 3200) {
            g_eye_closed = false;
            last_blink = now;
        }
    }

    /* 반짝이 끝난 직후: 해당 3x3 영역 다시 그려서 자국 제거 */
    if (g_sparkle_just_ended) {
        redraw_cells_around(g_sparkle_gx, g_sparkle_gy);
        g_sparkle_just_ended = 0;
    }

    // 그리기 업데이트
    if (!ate) {
        draw_cell(old_tail.x, old_tail.y, C_BLACK);
    }
    for (int i = 0; i < snake_len; i++) {
        draw_snake_part(snake[i].x, snake[i].y, i);
    }
    draw_apple(food_x, food_y);

    /* 과일 반짝: 3스텝 유지 후 제거 */
    if (g_sparkle_count > 0) {
        draw_eat_wifi_spread(g_sparkle_gx, g_sparkle_gy);
        g_sparkle_count--;
        if (g_sparkle_count == 0)
            g_sparkle_just_ended = 1;
    }

    return true;
}

// ==================== 화면 ====================

/* 메인 화면 뱀 애니: SNAKE 제목 아래 10픽셀 여백 (제목 y=60, 높이 21 → 60+21+10=91) */
#define MAIN_ANIM_Y    91
#define MAIN_SNAKE_X   90   /* 뱀 시작(머리 왼쪽 한계) */
#define MAIN_SNAKE_Y   MAIN_ANIM_Y
#define MAIN_APPLE_X   124
#define MAIN_APPLE_Y   MAIN_ANIM_Y
#define MAIN_BANANA_X  90
#define MAIN_BANANA_Y  MAIN_ANIM_Y
#define MAIN_ANIM_RIGHT_END  134  /* 오른쪽 끝 px (머리 = 134+16 = 150) */
#define MAIN_ANIM_LEFT       75   /* 바나나 먹고 15px 더 이동 시 머리 최좌측 */
#define MAIN_ANIM_STRIP_W    (MAIN_ANIM_RIGHT_END + 24 - MAIN_ANIM_LEFT)  /* 83 */

#define CONNECTED_ANIM_STEP_MS  380
/* 0~6 오른쪽 → 7~13 왼쪽(step13 바나나 먹기) → 14,15 바나나 먹고 15픽셀 더 이동 후 반복 */
#define CONNECTED_ANIM_STEPS    16

/* Press A to START: 사과 먹고 지나가기 → 바나나 등장 → 유턴해 바나나 먹기 → 사과 재등장 반복 */
static void draw_connected_snake_eat_apple(uint32_t now_ms)
{
    uint16_t head_col = display_swap(0x07E0);
    uint16_t body_col = display_swap(0x03C0);
    uint16_t banana_col = display_swap(0xFFE0);  /* 노랑 */
    int step = (int)((now_ms / CONNECTED_ANIM_STEP_MS) % CONNECTED_ANIM_STEPS);

    display_fill_rect(MAIN_ANIM_LEFT, MAIN_ANIM_Y, MAIN_ANIM_STRIP_W, 8, C_BLACK);

    int py = MAIN_ANIM_Y;
    int going_right = (step <= 6);
    int px;
    if (going_right) {
        /* 0:90, 1:98, 2:108(먹음), 3:116, 4:124, 5:132, 6:134(머리 150) */
        if (step <= 5)
            px = MAIN_SNAKE_X + step * 8;
        else
            px = MAIN_ANIM_RIGHT_END;  /* step 6: 머리만 2px 더 */
    } else {
        /* 왼쪽: 7→134 … 13→90(바나나 먹음), 14→82, 15→75(먹고 15픽셀 더 이동) */
        if (step <= 13)
            px = MAIN_ANIM_RIGHT_END - (step - 7) * 8;
        else if (step == 14)
            px = 82;   /* 8px 이동 */
        else
            px = 75;   /* 추가 7px → 총 15px */
    }

    if (going_right) {
        /* 몸통 두 마디 + 머리(오른쪽) */
        display_fill_rect(px + 0, py, 8, 8, body_col);
        display_fill_rect(px + 8, py, 8, 8, body_col);
        display_fill_rect(px + 16, py, 8, 8, head_col);
        /* 눈 오른쪽 — 가장자리에서 안쪽(5→4), y 2,5→3,5 */
        display_fill_rect(px + 16 + 4, py + 3, 2, 2, C_WHITE);
        display_fill_rect(px + 16 + 4, py + 5, 2, 2, C_WHITE);
        display_fill_rect(px + 16 + 5, py + 4, 1, 1, C_BLACK);
        display_fill_rect(px + 16 + 5, py + 6, 1, 1, C_BLACK);
        display_fill_rect(px + 16 + 3, py + 6, 2, 1, C_BLACK);
    } else {
        /* 머리(왼쪽) + 몸통 두 마디 */
        display_fill_rect(px + 0, py, 8, 8, head_col);
        display_fill_rect(px + 8, py, 8, 8, body_col);
        display_fill_rect(px + 16, py, 8, 8, body_col);
        /* 눈 왼쪽 — 가장자리에서 안쪽(1→2), y 2,5→3,5 */
        display_fill_rect(px + 2, py + 3, 2, 2, C_WHITE);
        display_fill_rect(px + 2, py + 5, 2, 2, C_WHITE);
        display_fill_rect(px + 2, py + 4, 1, 1, C_BLACK);
        display_fill_rect(px + 2, py + 6, 1, 1, C_BLACK);
        display_fill_rect(px + 3, py + 6, 2, 1, C_BLACK);
    }

    /* 사과: step 0,1에만 표시 (먹기 전) → 2에서 먹고 사라짐 → 15 끝나고 0으로 가면 사과 표시 */
    if (step <= 1) {
        display_fill_rect(MAIN_APPLE_X + 1, MAIN_APPLE_Y + 2, 6, 5, display_swap(0xF800));
        display_fill_rect(MAIN_APPLE_X + 3, MAIN_APPLE_Y + 0, 2, 2, display_swap(0x07E0));
        display_fill_rect(MAIN_APPLE_X + 2, MAIN_APPLE_Y + 3, 1, 1, C_WHITE);
    }

    /* 바나나: step 7~12에 표시, step 13에서 먹고 사라짐 */
    if (step >= 7 && step <= 12) {
        display_fill_rect(MAIN_BANANA_X, MAIN_BANANA_Y, 8, 8, banana_col);
        display_fill_rect(MAIN_BANANA_X + 3, MAIN_BANANA_Y + 0, 2, 2, display_swap(0x87E0)); /* 꼭대기 초록 */
    }
}

/* 메인(대기) 화면: 사과를 바라보는 즐거운 뱀 애니메이션 (픽셀 좌표) */
static void draw_main_happy_snake_apple(uint32_t anim_tick)
{
    uint16_t head_col = display_swap(0x07E0);
    uint16_t body_col = display_swap(0x03C0);
    int blink = (anim_tick / 500) % 2;

    display_fill_rect(MAIN_SNAKE_X, MAIN_ANIM_Y, MAIN_ANIM_STRIP_W, 8, C_BLACK);

    display_fill_rect(MAIN_SNAKE_X + 0, MAIN_SNAKE_Y, 8, 8, body_col);
    display_fill_rect(MAIN_SNAKE_X + 8, MAIN_SNAKE_Y, 8, 8, body_col);
    display_fill_rect(MAIN_SNAKE_X + 16, MAIN_SNAKE_Y, 8, 8, head_col);

    if (!blink) {
        display_fill_rect(MAIN_SNAKE_X + 16 + 5, MAIN_SNAKE_Y + 2, 2, 2, C_WHITE);
        display_fill_rect(MAIN_SNAKE_X + 16 + 5, MAIN_SNAKE_Y + 5, 2, 2, C_WHITE);
        display_fill_rect(MAIN_SNAKE_X + 16 + 6, MAIN_SNAKE_Y + 3, 1, 1, C_BLACK);
        display_fill_rect(MAIN_SNAKE_X + 16 + 6, MAIN_SNAKE_Y + 6, 1, 1, C_BLACK);
    } else {
        display_fill_rect(MAIN_SNAKE_X + 16 + 4, MAIN_SNAKE_Y + 3, 2, 1, C_BLACK);
        display_fill_rect(MAIN_SNAKE_X + 16 + 4, MAIN_SNAKE_Y + 5, 2, 1, C_BLACK);
    }
    display_fill_rect(MAIN_SNAKE_X + 16 + 3, MAIN_SNAKE_Y + 6, 2, 1, C_BLACK);

    display_fill_rect(MAIN_APPLE_X + 1, MAIN_APPLE_Y + 2, 6, 5, display_swap(0xF800));
    display_fill_rect(MAIN_APPLE_X + 3, MAIN_APPLE_Y + 0, 2, 2, display_swap(0x07E0));
    display_fill_rect(MAIN_APPLE_X + 2, MAIN_APPLE_Y + 3, 1, 1, C_WHITE);
}

static void screen_waiting(void)
{
    display_clear(C_BLACK);
    uint16_t title_col = display_hsv_to_rgb565(120, 255, 230);
    uint16_t dim       = display_hsv_to_rgb565(120, 150, 90);
    uint16_t gray      = display_hsv_to_rgb565(0, 0, 120);

    display_draw_title_center(60, "SNAKE", title_col, C_BLACK, 3);

    display_draw_hline(110, 40, 200, dim, 2);
    display_draw_title_center(130, "SCANNING", title_col, C_BLACK, 2);
    display_draw_string_center(154, ". . .", C_WHITE, C_BLACK, 2);
    display_draw_hline(178, 40, 200, dim, 2);

    display_draw_string_center(210, "Turn on", gray, C_BLACK, 1);
    display_draw_string_center(224, "BLE gamepad", gray, C_BLACK, 1);

    draw_main_happy_snake_apple(0);  /* 뱀은 맨 아래에 그려서 글자 안 가림 */
}

static void screen_connected(void)
{
    display_clear(C_BLACK);
    uint16_t title_col  = display_hsv_to_rgb565(120, 255, 230);
    uint16_t dim        = display_hsv_to_rgb565(120, 150, 90);
    uint16_t hint       = display_hsv_to_rgb565(0, 0, 160);
    uint16_t bracket_dim = display_hsv_to_rgb565(0, 0, 128);  /* [ ] , 50% 밝기 */

    display_draw_title_center(60, "SNAKE", title_col, C_BLACK, 3);

    display_draw_hline(120, 30, 210, dim, 2);
    display_draw_title_press_a(138, C_WHITE, bracket_dim, C_BLACK, 2);  /* [ A ] 여백 2px, [ ] 얇게+dim */
    display_draw_title_center(162, "TO START", C_WHITE, C_BLACK, 2);

    display_draw_string_center(210, "DPAD : MOVE", hint, C_BLACK, 1);
    display_draw_string_center_hint(224, "[ A ]  : RESTART", hint, bracket_dim, C_BLACK, 1);

    draw_connected_snake_eat_apple(0);
}

static void screen_game_over_draw(uint16_t title_color);

static void screen_game_over(void)
{
    screen_game_over_draw(display_hsv_to_rgb565(0, 255, 240));  /* 고정 빨간색 */
}

#define GAME_OVER_TITLE_Y  80

/* 게임오버 화면 그리기 */
static void screen_game_over_draw(uint16_t title_color)
{
    display_clear(C_BLACK);
    uint16_t hint         = display_hsv_to_rgb565(0, 0, 160);
    uint16_t bracket_dim  = display_hsv_to_rgb565(0, 0, 128);  /* [ ] , 50% 밝기 */

    display_draw_title_center(GAME_OVER_TITLE_Y, "GAME OVER", title_color, C_BLACK, 3);

    /* SCORE 글자 위 3픽셀 여백 */
#define GO_SCORE_MARGIN  3
    if (g_new_record) {
        display_draw_title_center(120, "NEW RECORD!", title_color, C_BLACK, 2);
        display_draw_title_center(148 + GO_SCORE_MARGIN, "SCORE ", C_WHITE, C_BLACK, 2);
    }
    char buf[32];
    snprintf(buf, sizeof(buf), "SCORE %d", score);
    display_draw_title_center(g_new_record ? 172 + GO_SCORE_MARGIN : 140 + GO_SCORE_MARGIN, buf, C_WHITE, C_BLACK, 2);
    int pm = g_game_over_play_sec / 60;
    int ps = g_game_over_play_sec % 60;
    snprintf(buf, sizeof(buf), "TIME %d:%02d", pm, ps);
    display_draw_string_center(g_new_record ? 188 + GO_SCORE_MARGIN : 156 + GO_SCORE_MARGIN, buf, hint, C_BLACK, 1);
    snprintf(buf, sizeof(buf), "BEST %d", g_hiscore);
    display_draw_string_center(g_new_record ? 204 + GO_SCORE_MARGIN : 172 + GO_SCORE_MARGIN, buf, hint, C_BLACK, 1);

    display_draw_string_center_hint(g_new_record ? 228 + GO_SCORE_MARGIN : 196 + GO_SCORE_MARGIN, "[ A ] : RETRY", hint, bracket_dim, C_BLACK, 1);
    display_draw_string_center(g_new_record ? 242 + GO_SCORE_MARGIN : 210 + GO_SCORE_MARGIN, "B : MAIN", hint, C_BLACK, 1);

    uint16_t credit = display_hsv_to_rgb565(0, 0, 100);  /* 하단 크레딧 (어두운 회색) */
    display_draw_string_center(282, "Developer Jinho Jung", credit, C_BLACK, 1);
    display_draw_string_center(294, "2026", credit, C_BLACK, 1);
}

// ==================== Main ====================

#define NVS_NAMESPACE "snake"
#define NVS_KEY_HISCORE "hi"

static void load_hiscore(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return;
    int32_t v = 0;
    if (nvs_get_i32(h, NVS_KEY_HISCORE, &v) == ESP_OK) g_hiscore = (int)v;
    nvs_close(h);
}

static void save_hiscore_if_new_record(void)
{
    if (score <= g_hiscore) return;
    g_hiscore = score;
    g_new_record = true;
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, NVS_KEY_HISCORE, (int32_t)g_hiscore);
    nvs_commit(h);
    nvs_close(h);
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    load_hiscore();

    esp_log_level_set("*", ESP_LOG_ERROR);
    esp_log_level_set(TAG, ESP_LOG_INFO);

    display_init();
    oled_init();
    screen_waiting();

    nimble_port_init();
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb  = on_sync;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = 0x07;
    ble_hs_cfg.sm_their_key_dist = 0x07;
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_svc_gap_init();
    nimble_port_freertos_init(ble_host_task);

    bool prev_a = false, prev_b = false;

    while (1) {
        uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        switch (g_state) {

        case STATE_WAITING: {
            if (g_ble_connected) {
                g_state = STATE_CONNECTED;
                screen_connected();
            }
            /* 메인 화면 즐거운 뱀 애니 (0.5초마다 눈 깜박) */
            static uint32_t s_main_anim_tick = 0;
            uint32_t tick = now / 500;
            if (tick != s_main_anim_tick) {
                s_main_anim_tick = tick;
                draw_main_happy_snake_apple(now);
            }
            oled_update(0, 0);
            break;
        }

        case STATE_CONNECTED: {
            if (!g_ble_connected) {
                g_state = STATE_WAITING;
                if (g_ble_connected) { g_state = STATE_CONNECTED; screen_connected(); }
                else screen_waiting();
                break;
            }
            /* 하단 뱀 → 사과 먹기 애니메이션: 스텝이 바뀔 때만 그리기 (깜빡임 방지) */
            {
                static int s_conn_anim_step = -1;
                int step = (int)((now / CONNECTED_ANIM_STEP_MS) % CONNECTED_ANIM_STEPS);
                if (step != s_conn_anim_step) {
                    s_conn_anim_step = step;
                    draw_connected_snake_eat_apple(now);
                }
            }
            if (g_gp_updated) {
                g_gp_updated = false;
                bool a = g_gp_a;
                bool b = g_gp_b;
                uint8_t d = g_gp_dpad;
                bool any = (d != 0) || a || b;
                prev_a = a;
                prev_b = b;
                if (any) {
                    snake_reset();
                    snake_draw_scene();
                    g_state = STATE_GAME;
                }
            }
            oled_update(0, 0);
            break;
        }

        case STATE_GAME: {
            if (!g_ble_connected) {
                g_state = STATE_WAITING;
                if (g_ble_connected) { g_state = STATE_CONNECTED; screen_connected(); }
                else screen_waiting();
                break;
            }

            /* 레벨업 플래시 비활성화 — 배경이 하얗게 변하는 현상 제거 */
            if (g_levelup_flash) g_levelup_flash = 0;

            /* 방향: 매 프레임 최신 dpad 반영 (BLE 패킷 대기 없이 반응) */
            {
                uint8_t dpad = g_gp_dpad;
                if (dpad == 1 || dpad == 8) { pending_dx = 0; pending_dy = -1; }   // UP
                else if (dpad == 5 || dpad == 2 || dpad == 4) { pending_dx = 0; pending_dy = 1; }  // DOWN (2,4,5 호환)
                else if (dpad == 7 || dpad == 6) { pending_dx = -1; pending_dy = 0; }  // LEFT
                else if (dpad == 3) { pending_dx = 1; pending_dy = 0; }   // RIGHT
            }
            if (g_gp_updated) {
                g_gp_updated = false;
                (void)g_gp_a;
                (void)g_gp_b;
            }

            /* 상단 HUD: 점수·경과 시간 (변경 시에만 다시 그림) */
            /* 레벨: 과일 2개마다 +1 (항상 올라가도록) */
            int level = 1 + g_fruits_eaten / 2;
            if (level < 1) level = 1;
            draw_game_hud(score, level);

            /* 방향 바꿨으면 다음 루프에서 바로 스텝 (즉시 반응) */
            if (pending_dx != dir_x || pending_dy != dir_y) {
                last_step_ms = now - step_ms;  /* 타이머 만료 → 다음 프레임에 스텝 */
            }
            // 스텝 진행
            if (now - last_step_ms >= step_ms) {
                last_step_ms = now;
                if (!snake_step_once()) {
                    g_state = STATE_GAME_OVER_ANIM;
                    g_game_over_anim_start_ms = now;
                    s_death_phase = -1;  /* 먼저 폭발 연출 */
                    s_death_erase_idx = -1;
                    s_death_last_step_ms = now;
                }
                oled_update(score, (now - g_game_start_ms) / 1000);
            }
            break;
        }

        case STATE_GAME_OVER_ANIM: {
            if (!g_ble_connected) {
                g_state = STATE_WAITING;
                if (g_ble_connected) { g_state = STATE_CONNECTED; screen_connected(); }
                else screen_waiting();
                break;
            }
            uint32_t elapsed = now - g_game_over_anim_start_ms;

            if (s_death_phase == -1) {
                /* 폭발: 백색 플래시 없이 도트 파편만 */
                display_clear(C_BLACK);
                draw_fence();
                if (elapsed < 220) {
                    draw_explosion_fragments(g_death_gx, g_death_gy, 1);
                } else if (elapsed < DEATH_EXPLOSION_MS) {
                    draw_explosion_fragments(g_death_gx, g_death_gy, 0);
                }
                if (elapsed >= DEATH_EXPLOSION_MS) {
                    /* 붉은 뱀 단계 생략, 바로 꼬리 지우기 */
                    s_death_phase = 1;
                    s_death_erase_idx = snake_len - 1;
                    s_death_last_step_ms = now;
                }
            } else if (s_death_phase == 1) {
                if (s_death_erase_idx >= 0 && now - s_death_last_step_ms >= DEATH_ERASE_MS) {
                    draw_cell(snake[s_death_erase_idx].x, snake[s_death_erase_idx].y, C_BLACK);
                    s_death_erase_idx--;
                    s_death_last_step_ms = now;
                }
                if (s_death_erase_idx < 0) {
                    save_hiscore_if_new_record();
                    g_game_over_play_sec = (int)((now - g_game_start_ms) / 1000);
                    g_state = STATE_GAME_OVER;
                    screen_game_over();
                }
            }
            break;
        }

        case STATE_GAME_OVER: {
            if (!g_ble_connected) {
                g_state = STATE_WAITING;
                if (g_ble_connected) { g_state = STATE_CONNECTED; screen_connected(); }
                else screen_waiting();
                break;
            }
            if (g_gp_updated) {
                g_gp_updated = false;
                bool a = g_gp_a;
                bool b = g_gp_b;
                prev_a = a;
                prev_b = b;
                if (b) {
                    g_state = STATE_WAITING;
                    if (g_ble_connected) { g_state = STATE_CONNECTED; screen_connected(); }
                    else screen_waiting();
                } else if (a) {
                    snake_reset();
                    snake_draw_scene();
                    g_state = STATE_GAME;
                }
            }
            break;
        }
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
