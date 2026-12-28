/*
 * Custom Human-like Macro Module for ZMK (Ported from Keychron C2 Pro 8K QMK keymap.c)
 * Target: Keychron B1 Pro (keychron_bpro branch)
 * Includes:
 *   - All indicator LEDs forced OFF when idle (500ms refresh + boot init)
 *   - Macro-only blinking (F10: caps_led, F11: blue_led, F12: myled_r/g/b)
 *   - Exclusion of direct switch/charging positions (77~81: m/w, bt, 24g, ch, ch done)
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/init.h>
#include <zephyr/devicetree.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zmk/event_manager.h>
#include <zmk/events/keycode_state_changed.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/keys.h>
#include <dt-bindings/zmk/keys.h>

#define TIMER_DIFF_32(now, start) ((uint32_t)((now) - (start)))
#define timer_read32()            k_uptime_get_32()

// B1 Pro 오버레이 기준 실제 키는 인덱스 0~76(77개)
// 인덱스 77~81은 RC(8,0)~RC(8,4) (m/w, bt, 24g, ch, ch done) 스위치/충전 핀이므로 제외
#define PHYS_KEY_POS_LIMIT        77U

// =========================================================================
// [1] 사용자 설정 (시간은 모두 ms 단위: 1000ms = 1초)
// =========================================================================
#define TOGGLE_KEY             F12         // 메인 매크로 ON/OFF 토글 키
#define MAIN_KEY               SPACE       // 메인 액션 키 (스페이스바)
#define LEFT_KEY               LEFT        // 왼쪽 방향키
#define RIGHT_KEY              RIGHT       // 오른쪽 방향키

// 메인 키 안전 상한선
#define MAIN_WAIT_HARD_MAX     7900        // 일반 대기 최대 상한: 7.9초 이하
#define MAIN_HOLD_HARD_MAX     9500        // 최대 누름 시간: 9.5초 이하

// 메인 키 기본 리듬
#define MAIN_WAIT_MIN          2200        // 기본 최소 쉬는 시간 (2.2초)
#define MAIN_WAIT_MAX          6550        // 기본 최대 쉬는 시간
#define MAIN_HOLD_MIN          180         // 기본 단타 최소 누름 (0.18초)
#define MAIN_HOLD_MAX          680         // 기본 단타 최대 누름 (0.68초)
#define MAIN_LONG_HOLD_PCT     12          // 가끔 길게 누를 확률 (12%)
#define MAIN_LONG_HOLD_MIN     750         // 긴 누름 최소 시간 (0.75초)
#define MAIN_LONG_HOLD_MAX     1650        // 긴 누름 최대 시간 (1.65초)

// 리듬 관성(자기상관) 및 우측 꼬리(비대칭) 지연 설정
#define MAIN_WAIT_INERTIA_PCT  28          // 직전 대기 시간 반영 비율 (28%)
#define MAIN_TAIL_CHANCE_PCT   9           // 가끔 살짝 늦어질 확률 (9%)
#define MAIN_TAIL_EXTRA_MIN    450         // 우측 꼬리 추가 지연 최소 (0.45초)
#define MAIN_TAIL_EXTRA_MAX    1450        // 우측 꼬리 추가 지연 최대 (1.45초)

// 스페이스바 2·3연타 연속 입력 및 9~12초 미세 휴식
#define MAIN_BURST_PCT         9           // 보통 모드 연속 입력 확률 (9%, 집중 14%, 딴짓 3%)
#define MAIN_BURST_TRIPLE_PCT  30          // 연속 입력 중 3연타 비율 (30%, 나머지 70%는 2연타)
#define MAIN_BURST_HOLD_MIN    100         // 연타 중 누름 최소 (0.10초)
#define MAIN_BURST_HOLD_MAX    240         // 연타 중 누름 최대 (0.24초)
#define MAIN_BURST_GAP_MIN     140         // 연타 타간 간격 최소 (0.14초)
#define MAIN_BURST_GAP_MAX     420         // 연타 타간 간격 최대 (0.42초)
#define MAIN_BURST_LAST_LONG   18          // 연타 마지막 타를 살짝 길게 누를 확률 (18%)
#define MAIN_LONG_PAUSE_PCT    2           // 가끔 9~12초 쉴 확률 (2%, 집중 1%, 딴짓 6%)
#define MAIN_LONG_PAUSE_MIN    9000        // 미세 휴식 최소 (9초)
#define MAIN_LONG_PAUSE_MAX    12000       // 미세 휴식 최대 (12초)

// 좌·우 방향키 단일 랜덤 + 짧은 톡 + 간헐적 더블탭 + 누적 합시간 정밀 균형
#define DIR_WAIT_MIN           20000       // 이동 간격 최소 (20초)
#define DIR_WAIT_MAX           40000       // 이동 간격 최대 (40초)
#define DIR_WAIT_HARD_MAX      62000       // 드리프트·딴짓 모드 포함 상한
#define DIR_HOLD_MIN           100         // 이동 누름 최소 (0.10초)
#define DIR_HOLD_MAX           240         // 이동 누름 최대 (0.24초)
#define DIR_HOLD_HARD_MAX      340         // 드리프트 포함 상한
#define DIR_TO_MAIN_GAP_MIN    35          // 방향키 -> 스페이스 겹침 최소 지연 (0.035초)
#define DIR_TO_MAIN_GAP_MAX    110         // 방향키 -> 스페이스 겹침 최대 지연 (0.110초)
#define DIR_DTAP_CHANCE_PCT    24          // 간헐적 더블탭 확률 (24%)
#define DIR_DTAP_GAP_MIN       110         // 더블탭 1타-2타 간격 최소 (0.11초)
#define DIR_DTAP_GAP_MAX       230         // 더블탭 1타-2타 간격 최대 (0.23초)
#define DIR_DTAP_2ND_MIN       85          // 더블탭 2타 누름 최소 (0.085초)
#define DIR_DTAP_2ND_MAX       195         // 더블탭 2타 누름 최대 (0.195초)
#define DIR_MILD_DRIFT_MS      60          // 0.06초 이상 치우치면 반대쪽 확률 62%
#define DIR_SOFT_DRIFT_MS      150         // 0.15초 이상 치우치면 반대쪽 확률 82%
#define DIR_HARD_DRIFT_MS      380         // 0.38초 이상 치우치면 반대쪽 강제 보정
#define DIR_BALANCE_JITTER_MS  45          // 보정 방향 누름 시 누적 오차 기준 ±45ms 가우시안 분산

// 짧은 좌우 왕복 이동 패턴 (5~10분마다 2회 이동 -> 1~2.4초 뒤 원위치 복귀)
#define DIR_RT_WAIT_MIN        300000      // 왕복 간격 최소 (5분)
#define DIR_RT_WAIT_MAX        600000      // 왕복 간격 최대 (10분)
#define DIR_RT_WAIT_HARD_MAX   750000      // 드리프트 포함 상한
#define DIR_RT_HOLD_MIN        100         // 왕복 1타 최소 누름 (0.10초)
#define DIR_RT_HOLD_MAX        210         // 왕복 1타 최대 누름 (0.21초)
#define DIR_RT_GAP_MIN         115         // 왕복 연타 간격 최소 (0.115초)
#define DIR_RT_GAP_MAX         235         // 왕복 연타 간격 최대 (0.235초)
#define DIR_RT_TURN_MIN        1000        // 왕복 반환 전 대기 최소 (1.0초)
#define DIR_RT_TURN_MAX        2400        // 왕복 반환 전 대기 최대 (2.4초)
#define DIR_RT_JITTER_MS       25          // 복귀 누적 시간 보정 분산 (±25ms)
#define DIR_RT_RET_HARD_MAX    450         // 1회 복귀 걷기 최대 누름 상한 (0.45초)

// Q(60~80초), W/E/R(2~3분) 간헐적 입력 + 스페이스 겹침 시 1회 재입력
#define SUB_KEY_COUNT          4
#define SUB_Q_WAIT_MIN         60000       // Q 최소 60초
#define SUB_Q_WAIT_MAX         80000       // Q 최대 80초
#define SUB_Q_WAIT_HARD_MAX    96000       // Q 드리프트 포함 상한
#define SUB_WAIT_MIN           120000      // W, E, R 최소 2분
#define SUB_WAIT_MAX           180000      // W, E, R 최대 3분
#define SUB_WAIT_HARD_MAX      216000      // W, E, R 드리프트 포함 상한
#define SUB_HOLD_MIN           120         // 최소 0.12초
#define SUB_HOLD_MAX           320         // 최대 0.32초
#define SUB_HOLD_HARD_MAX      450         // 드리프트 포함 상한
#define SUB_RETRY_GAP_MIN      350         // 스페이스 겹침 후 1회 재입력 최소 대기 (0.35초)
#define SUB_RETRY_GAP_MAX      850         // 스페이스 겹침 후 1회 재입력 최대 대기 (0.85초)

// 간헐적 점프 (왼쪽 Alt: 방향키 선입력 롤오버 이원화 + 릴리즈 분산, 25ms 고정 분기 제거)
#define JUMP_KEY               LALT        // 왼쪽 Alt
#define JUMP_WAIT_MIN          45000       // 점프 간격 최소 (45초)
#define JUMP_WAIT_MAX          110000      // 점프 간격 최대 (110초)
#define JUMP_WAIT_HARD_MAX     165000      // 드리프트·딴짓 모드 포함 상한
#define JUMP_HOLD_MIN          70          // 점프 누름 최소 (0.07초)
#define JUMP_HOLD_MAX          220         // 점프 누름 최대 (0.22초)
#define JUMP_HOLD_HARD_MAX     290         // 드리프트 포함 상한
#define JUMP_WITH_DIR_PCT      70          // 방향키 먼저 누르고 점프할 확률 (70%)
#define JUMP_ROLLOVER_MIN      25          // 일반 롤오버 최소 지연 (0.025초)
#define JUMP_ROLLOVER_MAX      115         // 일반 롤오버 최대 지연 (0.115초)
#define JUMP_ROLLOVER_HARD_MAX 150         // 일반 롤오버 드리프트 상한
#define JUMP_WALK_CHANCE_PCT   22          // 살짝 걷다 점프할 확률 (22%)
#define JUMP_WALK_DELAY_MIN    120         // 걷다 점프 최소 지연 (0.12초)
#define JUMP_WALK_DELAY_MAX    240         // 걷다 점프 최대 지연 (0.24초)
#define JUMP_WALK_HARD_MAX     310         // 걷다 점프 드리프트 상한
#define JUMP_DIR_MARGIN_MIN    25          // 점프 직후 방향키 최소 추가 유지 (0.025초)
#define JUMP_DIR_MARGIN_MAX    95          // 점프 직후 방향키 최대 추가 유지 (0.095초)
#define JUMP_DIR_EXT_PCT       35          // 점프 동반 시 공중 방향키 연장 유지 확률 (35%)
#define JUMP_DIR_EXT_HOLD_MIN  200         // 공중 방향키 연장 최소 (0.20초)
#define JUMP_DIR_EXT_HOLD_MAX  330         // 공중 방향키 연장 최대 (0.33초)
#define JUMP_DIR_HOLD_HARD_MAX 430         // 점프 동반 방향키 누름 상한 (0.43초)

// 간헐적 인벤토리 열기/닫기 (I 키: 12~25분 주기, 전후 호흡 + 확인 시간 3구간 분산)
#define INV_KEY                I           // 인벤토리 키
#define INV_WAIT_MIN           720000      // 반복 간격 최소 (12분)
#define INV_WAIT_MAX           1500000     // 반복 간격 최대 (25분)
#define INV_WAIT_HARD_MAX      1800000     // 드리프트 포함 상한 (30분)
#define INV_PRE_GAP_MIN        300         // 사냥 키 정지 후 열기 전 텀 최소 (0.30초)
#define INV_PRE_GAP_MAX        850         // 사냥 키 정지 후 열기 전 텀 최대 (0.85초)
#define INV_POST_GAP_MIN       280         // 열기/닫기 직후 타 매크로 재개 전 텀 최소 (0.28초)
#define INV_POST_GAP_MAX       750         // 열기/닫기 직후 타 매크로 재개 전 텀 최대 (0.75초)
#define INV_QUICK_PCT          38          // 빠른 훑어보기 확률 (38%)
#define INV_QUICK_MIN          700         // 빠른 확인 최소 (0.70초)
#define INV_QUICK_MAX          1500        // 빠른 확인 최대 (1.50초)
#define INV_OPEN_MIN           2100        // 일반 확인 최소 (2.10초)
#define INV_OPEN_MAX           4300        // 일반 확인 최대 (4.30초)
#define INV_LONG_PCT           15          // 길게 확인 확률 (15%)
#define INV_LONG_MIN           4500        // 긴 확인 최소 (4.50초)
#define INV_LONG_MAX           6800        // 긴 확인 최대 (6.80초)
#define INV_HOLD_MIN           80          // I 키 누름 최소 (0.08초)
#define INV_HOLD_MAX           180         // I 키 누름 최대 (0.18초)
#define INV_HOLD_HARD_MAX      250         // 드리프트 포함 상한

// F12 무입력 타이머 -> F6 1회 입력 후 전체 매크로 정지 (좌·우 Ctrl 입력 시에만 17분 리셋)
#define F6_IDLE_KEY            F6          // 타이머 만료 시 누를 키
#define F6_IDLE_WAIT_MIN       1021000     // 기본 최소 대기: 17분 1초
#define F6_IDLE_WAIT_MAX       1032000     // 기본 최대 대기: 17분 12초
#define F6_HOLD_MIN            90          // F6 누름 최소 시간 (0.09초)
#define F6_HOLD_MAX            180         // F6 누름 최대 시간 (0.18초)

// F11 독립 타이머 설정 (켠 직후 8번 1회 입력 + 이후 1810~1830초마다 반복)
#define F11_TOGGLE_KEY         F11         // 8번 키 타이머 ON/OFF 토글 키
#define KEY8_TARGET            N8          // 상단 숫자 8
#define KEY8_WAIT_MIN          1810000     // 최소 대기 시간: 1810초 (ms)
#define KEY8_WAIT_MAX          1830000     // 최대 대기 시간: 1830초 (ms)
#define KEY8_HOLD_MIN          110         // 누름 최소 시간 (0.11초)
#define KEY8_HOLD_MAX          240         // 누름 최대 시간 (0.24초)

// F10 독립 시퀀스 설정 (켠 직후 1회 실행 + 주기 편차/스킵 + 숨 고르기 + 내부 멈칫거림 + 종료 여유 텀)
#define F10_TOGGLE_KEY         F10         // F10 시퀀스 ON/OFF 토글 키
#define F10_WAIT_MIN           108000      // 반복 간격 최소 (108초)
#define F10_WAIT_MAX           132000      // 반복 간격 최대 (132초)
#define F10_TAIL_CHANCE_PCT    12          // 가끔 늦어질 확률 (12%)
#define F10_TAIL_EXTRA_MIN     4000        // 우측 꼬리 추가 지연 최소 (4초)
#define F10_TAIL_EXTRA_MAX     14000       // 우측 꼬리 추가 지연 최대 (14초)
#define F10_HOLD_MIN           75          // 시퀀스 내 키 누름 최소 (0.075초)
#define F10_HOLD_MAX           155         // 시퀀스 내 키 누름 최대 (0.155초)
#define F10_GAP_SAME_MIN       90          // 같은 키 연타 간격 최소 (0.09초)
#define F10_GAP_SAME_MAX       195         // 같은 키 연타 간격 최대 (0.195초)
#define F10_GAP_SWITCH_MIN     130         // 다른 키 전환 간격 최소 (0.13초)
#define F10_GAP_SWITCH_MAX     280         // 다른 키 전환 간격 최대 (0.28초)
#define F10_HESITATE_PCT       20          // 키 전환 시 멈칫거릴 확률 (20%)
#define F10_HESITATE_MIN       200         // 멈칫거림 추가 지연 최소 (0.20초)
#define F10_HESITATE_MAX       460         // 멈칫거림 추가 지연 최대 (0.46초)
#define F10_POST_GAP_MIN       280         // Enter 직후 타 매크로 재개 전 여유 최소 (0.28초)
#define F10_POST_GAP_MAX       750         // Enter 직후 타 매크로 재개 전 여유 최대 (0.75초)
#define F10_SKIP_CHANCE_PCT    13          // 가끔 한 주기를 건너뛸 확률 (13%)
#define F10_SKIP_WAIT_MIN      180000      // 주기 건너뛸 때 최소 대기 (180초)
#define F10_SKIP_WAIT_MAX      260000      // 주기 건너뛸 때 최대 대기 (260초)
#define F10_PRE_GAP_MIN        400         // 사냥 키 정지 후 F10 첫 키 전 숨 고르기 최소 (0.4초)
#define F10_PRE_GAP_MAX        1200        // 사냥 키 정지 후 F10 첫 키 전 숨 고르기 최대 (1.2초)
#define F10_SEQ_MAX_LEN        6
#define F10_RATIO_PRESET_COUNT 5

// 서로 다른 매크로 키 간 전환 텀 보호
#define GLOBAL_KEY_GAP_MIN     90          // 최소 90ms
#define GLOBAL_KEY_GAP_MAX     220         // 최대 220ms

// 장기 피로도 드리프트 (20~40분마다 ±5~8%씩 변동)
#define DRIFT_INTERVAL_MIN     1200000     // 20분
#define DRIFT_INTERVAL_MAX     2400000     // 40분
#define DRIFT_SCALE_MIN        90          // 0.90배
#define DRIFT_SCALE_MAX        120         // 1.20배
#define DRIFT_STEP_MIN         5           // 1회 최소 변동폭 (5%)
#define DRIFT_STEP_MAX         8           // 1회 최대 변동폭 (8%)

// 집중 / 보통 / 딴짓 3단계 리듬 모드 (2~6분마다 전환)
#define MOOD_FOCUS_MIN         120000      // 집중 유지 최소 (2분)
#define MOOD_FOCUS_MAX         300000      // 집중 유지 최대 (5분)
#define MOOD_NORMAL_MIN        180000      // 보통 유지 최소 (3분)
#define MOOD_NORMAL_MAX        360000      // 보통 유지 최대 (6분)
#define MOOD_LAZY_MIN          120000      // 딴짓 유지 최소 (2분)
#define MOOD_LAZY_MAX          240000      // 딴짓 유지 최대 (4분)
#define MOOD_FOCUS_WAIT_PCT    85          // 집중: 스페이스 대기 0.85배
#define MOOD_FOCUS_HOLD_PCT    92          // 집중: 누름 0.92배
#define MOOD_FOCUS_ACT_PCT     90          // 집중: 방향키/점프 간격 0.90배
#define MOOD_LAZY_WAIT_PCT     115         // 딴짓: 스페이스 대기 1.15배
#define MOOD_LAZY_HOLD_PCT     108         // 딴짓: 누름 1.08배
#define MOOD_LAZY_ACT_PCT      125         // 딴짓: 방향키/점프 간격 1.25배

// 수동 입력 종료 후 일시정지 시간 (약 4초)
#define MANUAL_PAUSE_MIN       3600        // 3.6초
#define MANUAL_PAUSE_MAX       4600        // 4.6초

// B1 Pro 2KRO 대응: F10 + F12 2키 동시 2초 홀드 PC 종료 설정
#define PWR_HOLD_MS            2000        // 2개 키 동시 유지 시간 (2초)
#define PWR_PULSE_MS           100         // K_PWR 송신 유지 시간 (0.1초)

// =========================================================================
// [2] 내부 상태 변수
// =========================================================================
static bool     macro_sending         = false;
static uint32_t phys_held_mask[4]     = { 0, 0, 0, 0 }; // 0~76 실제 키 물리 홀드 추적

static bool     macro_active          = false;
static uint32_t rng_state             = 0x1A2B3C4D;

static bool     main_pressed          = false;
static uint8_t  main_taps_left        = 0;
static uint32_t main_timer            = 0;
static uint32_t main_target_ms        = 0;
static uint32_t last_main_wait_ms     = 0;
static bool     last_main_was_special = false;

static bool     dir_pressed           = false;
static uint32_t current_dir_key       = LEFT_KEY;
static uint32_t dir_timer             = 0;
static uint32_t dir_target_ms         = 0;
static int32_t  dir_balance_ms        = 0;
static uint8_t  dir_taps_left         = 0;
static bool     last_dir_was_dtap     = false;
static uint32_t dir_moved_ms          = 0;
static uint32_t dir_seg_start         = 0;
static bool     dir_blocked_by_main   = false;
static uint32_t dir_to_main_gap_ms    = 60;

static uint8_t  rt_stage              = 0; // 0:대기, 1:이동중, 2:복귀대기, 3:복귀중
static bool     rt_pressed            = false;
static uint32_t rt_dir_key            = RIGHT_KEY;
static uint8_t  rt_taps_left          = 0;
static uint32_t rt_out_total_ms       = 0;
static uint32_t rt_timer              = 0;
static uint32_t rt_target_ms          = 0;

static const uint32_t sub_keys[SUB_KEY_COUNT]    = { Q, W, E, R };
static bool     sub_pressed[SUB_KEY_COUNT]       = { false, false, false, false };
static bool     sub_overlapped[SUB_KEY_COUNT]    = { false, false, false, false };
static bool     sub_retry_pending[SUB_KEY_COUNT] = { false, false, false, false };
static uint32_t sub_timer[SUB_KEY_COUNT]         = { 0, 0, 0, 0 };
static uint32_t sub_target_ms[SUB_KEY_COUNT]     = { 0, 0, 0, 0 };

static bool     jump_pressed          = false;
static bool     jump_after_dir        = false;
static uint32_t jump_timer            = 0;
static uint32_t jump_target_ms        = 0;

static bool     inv_preparing         = false;
static bool     inv_pressed           = false;
static bool     inv_open              = false;
static uint32_t inv_timer             = 0;
static uint32_t inv_target_ms         = 0;

static bool     f6_pressed            = false;
static uint32_t f12_idle_timer        = 0;
static uint32_t f6_target_ms          = F6_IDLE_WAIT_MIN;
static uint32_t f6_hold_timer         = 0;
static uint32_t f6_hold_target        = 120;

static bool     f11_active            = false;
static bool     key8_pressed          = false;
static uint32_t key8_timer            = 0;
static uint32_t key8_target_ms        = 0;

static const uint8_t f10_ratio_presets[F10_RATIO_PRESET_COUNT] = { 50, 70, 30, 60, 40 };
static bool     f10_active            = false;
static bool     f10_preparing         = false;
static bool     f10_seq_running       = false;
static bool     f10_seq_pressed       = false;
static bool     f10_skip_next_pregap  = false;
static bool     last_f10_was_skip     = false;
static uint32_t f10_seq_keys[F10_SEQ_MAX_LEN] = { 0 };
static uint8_t  f10_seq_len           = 0;
static uint8_t  f10_seq_idx           = 0;
static uint32_t f10_timer             = 0;
static uint32_t f10_target_ms         = 0;
static uint8_t  f10_pat_a_pct         = 50;
static uint8_t  f10_ratio_runs_left   = 0;
static bool     f10_manual_cooldown   = false;
static uint32_t f10_manual_timer      = 0;
static uint32_t f10_manual_target     = 4000;

static uint32_t last_any_press_timer  = 0;
static uint32_t current_key_gap_ms    = 120;

static uint32_t drift_timer           = 0;
static uint32_t drift_interval        = 1800000;
static uint16_t drift_scale_pct       = 100;

enum {
    MOOD_FOCUS  = 0,
    MOOD_NORMAL = 1,
    MOOD_LAZY   = 2,
};
static uint8_t  mood_state            = MOOD_NORMAL;
static uint32_t mood_timer            = 0;
static uint32_t mood_target_ms        = 240000;

static bool     manual_paused         = false;
static uint32_t pause_start_timer     = 0;
static uint32_t manual_pause_timer    = 0;
static uint32_t manual_pause_target   = 4000;

static bool     f10_held              = false;
static bool     f12_held              = false;
static bool     pwr_arming            = false;
static bool     pwr_pressed           = false;
static bool     pwr_sent              = false;
static uint32_t pwr_arm_timer         = 0;
static uint32_t pwr_pulse_timer       = 0;

static void macro_work_handler(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(macro_work, macro_work_handler);

// =========================================================================
// [2-2] B1 Pro 상단 상태 표시등 (평소 전체 강제 소등 / 매크로 ON 시만 점멸)
// =========================================================================
#if DT_NODE_EXISTS(DT_NODELABEL(caps_led))
static const struct gpio_dt_spec led_caps = GPIO_DT_SPEC_GET(DT_NODELABEL(caps_led), gpios);
static bool led_caps_inited = false;
#endif

#if DT_NODE_EXISTS(DT_NODELABEL(blue_led))
static const struct gpio_dt_spec led_bt = GPIO_DT_SPEC_GET(DT_NODELABEL(blue_led), gpios);
static bool led_bt_inited = false;
#endif

#if DT_NODE_EXISTS(DT_NODELABEL(led_24g))
static const struct gpio_dt_spec led_rf = GPIO_DT_SPEC_GET(DT_NODELABEL(led_24g), gpios);
static bool led_rf_inited = false;
#endif

#if DT_NODE_EXISTS(DT_NODELABEL(numlock_led))
static const struct gpio_dt_spec led_num = GPIO_DT_SPEC_GET(DT_NODELABEL(numlock_led), gpios);
static bool led_num_inited = false;
#endif

#if DT_NODE_EXISTS(DT_NODELABEL(myled_r))
static const struct gpio_dt_spec led_r = GPIO_DT_SPEC_GET(DT_NODELABEL(myled_r), gpios);
static bool led_r_inited = false;
#endif

#if DT_NODE_EXISTS(DT_NODELABEL(myled_g))
static const struct gpio_dt_spec led_g = GPIO_DT_SPEC_GET(DT_NODELABEL(myled_g), gpios);
static bool led_g_inited = false;
#endif

#if DT_NODE_EXISTS(DT_NODELABEL(myled_b))
static const struct gpio_dt_spec led_b = GPIO_DT_SPEC_GET(DT_NODELABEL(myled_b), gpios);
static bool led_b_inited = false;
#endif

static __maybe_unused void macro_led_set(const struct gpio_dt_spec *spec, bool *inited, bool on) {
    if (!device_is_ready(spec->port)) return;
    if (!(*inited)) {
        gpio_pin_configure_dt(spec, on ? GPIO_OUTPUT_ACTIVE : GPIO_OUTPUT_INACTIVE);
        *inited = true;
        return;
    }
    gpio_pin_set_dt(spec, on ? 1 : 0);
}

static void update_macro_leds(uint32_t now) {
    // 미사용 LED(2.4G 초록등, NumLock)는 평소·매크로 중 항상 소등
#if DT_NODE_EXISTS(DT_NODELABEL(led_24g))
    macro_led_set(&led_rf, &led_rf_inited, false);
#endif
#if DT_NODE_EXISTS(DT_NODELABEL(numlock_led))
    macro_led_set(&led_num, &led_num_inited, false);
#endif

    // 1) F10 위 [A] Caps LED: OFF 시 소등 / ON 시 점멸
#if DT_NODE_EXISTS(DT_NODELABEL(caps_led))
    bool f10_on = f10_active
                ? (f10_seq_running ? ((now % 200U) < 100U) : ((now % 1500U) < 100U))
                : false;
    macro_led_set(&led_caps, &led_caps_inited, f10_on);
#endif

    // 2) F11 위 [2.4G/BT] 파랑 LED: OFF 시 소등 / ON 시 점멸
#if DT_NODE_EXISTS(DT_NODELABEL(blue_led))
    bool f11_on = f11_active
                ? (key8_pressed ? true : ((now % 1500U) < 100U))
                : false;
    macro_led_set(&led_bt, &led_bt_inited, f11_on);
#endif

    // 3) F12 위 배터리 RGB LED: OFF 시 소등 / ON 시 상태별 점멸
    bool r_on = false, g_on = false, b_on = false;
    if (pwr_arming || pwr_pressed) {
        r_on = true;
    } else if (macro_active) {
        if (manual_paused) {
            b_on = ((now % 400U) < 150U);
        } else {
            uint32_t elapsed = TIMER_DIFF_32(now, f12_idle_timer);
            uint32_t remain  = (f6_target_ms > elapsed) ? (f6_target_ms - elapsed) : 0;
            if (remain <= 120000U) {
                r_on = ((now % 600U) < 150U);
            } else {
                g_on = ((now % 1500U) < 100U);
            }
        }
    }

#if DT_NODE_EXISTS(DT_NODELABEL(myled_r))
    macro_led_set(&led_r, &led_r_inited, r_on);
#endif
#if DT_NODE_EXISTS(DT_NODELABEL(myled_g))
    macro_led_set(&led_g, &led_g_inited, g_on);
#endif
#if DT_NODE_EXISTS(DT_NODELABEL(myled_b))
    macro_led_set(&led_b, &led_b_inited, b_on);
#endif
}

// =========================================================================
// [3] ZMK 키 송신·감지 어댑터 및 난수 유틸리티
// =========================================================================
static void register_code(uint32_t encoded) {
    macro_sending = true;
    ZMK_EVENT_RAISE(zmk_keycode_state_changed_from_encoded(encoded, true, k_uptime_get()));
    macro_sending = false;
}

static void unregister_code(uint32_t encoded) {
    macro_sending = true;
    ZMK_EVENT_RAISE(zmk_keycode_state_changed_from_encoded(encoded, false, k_uptime_get()));
    macro_sending = false;
}

static bool ev_matches(const struct zmk_keycode_state_changed *ev, uint32_t encoded) {
    uint16_t page = ZMK_HID_USAGE_PAGE(encoded);
    uint16_t id   = ZMK_HID_USAGE_ID(encoded);
    if (!page) {
        page = HID_USAGE_KEY;
    }
    return (ev->usage_page == page) && (ev->keycode == id);
}

static bool is_any_physical_key_held(void) {
    return (phys_held_mask[0] | phys_held_mask[1] | phys_held_mask[2] | phys_held_mask[3]) != 0;
}

static bool macro_needs_tick(void) {
    return macro_active || f11_active || f10_active || pwr_arming || pwr_pressed;
}

static void ensure_macro_tick_running(void) {
    if (macro_needs_tick()) {
        k_work_reschedule(&macro_work, K_MSEC(1));
    }
}

static uint32_t xorshift32(void) {
    uint32_t x = rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x ? x : 0xA5A5A5A5;
    return rng_state;
}

static void mix_entropy(void) {
    rng_state ^= timer_read32() + 0x9E3779B9 + (rng_state << 6) + (rng_state >> 2);
    if (rng_state == 0) rng_state = 0x12345678;
}

static uint32_t rand_range(uint32_t min_val, uint32_t max_val) {
    if (max_val <= min_val) return min_val;
    return min_val + (xorshift32() % (max_val - min_val + 1));
}

static uint32_t rand_quasi_gaussian(uint32_t min_val, uint32_t max_val) {
    uint32_t s = rand_range(min_val, max_val)
               + rand_range(min_val, max_val)
               + rand_range(min_val, max_val);
    return s / 3;
}

static uint16_t effective_wait_scale(void) {
    uint16_t m = (mood_state == MOOD_FOCUS) ? MOOD_FOCUS_WAIT_PCT
               : (mood_state == MOOD_LAZY)  ? MOOD_LAZY_WAIT_PCT
               : 100;
    return (uint16_t)(((uint32_t)drift_scale_pct * m) / 100);
}

static uint16_t effective_hold_scale(void) {
    uint16_t m = (mood_state == MOOD_FOCUS) ? MOOD_FOCUS_HOLD_PCT
               : (mood_state == MOOD_LAZY)  ? MOOD_LAZY_HOLD_PCT
               : 100;
    return (uint16_t)(((uint32_t)drift_scale_pct * m) / 100);
}

static uint16_t effective_act_wait_scale(void) {
    uint16_t m = (mood_state == MOOD_FOCUS) ? MOOD_FOCUS_ACT_PCT
               : (mood_state == MOOD_LAZY)  ? MOOD_LAZY_ACT_PCT
               : 100;
    return (uint16_t)(((uint32_t)drift_scale_pct * m) / 100);
}

static uint32_t rand_scaled_gaussian(uint32_t base_min, uint32_t base_max, uint32_t hard_max, uint16_t scale_pct) {
    uint32_t scaled_min = (base_min * scale_pct) / 100;
    uint32_t scaled_max = (base_max * scale_pct) / 100;

    if (scaled_max > hard_max) {
        scaled_max = hard_max;
    }
    if (scaled_min > scaled_max) {
        scaled_min = scaled_max;
    }
    return rand_quasi_gaussian(scaled_min, scaled_max);
}

static uint32_t rand_drifted_gaussian(uint32_t base_min, uint32_t base_max, uint32_t hard_max) {
    return rand_scaled_gaussian(base_min, base_max, hard_max, drift_scale_pct);
}

static uint8_t pick_initial_mood(void) {
    uint32_t roll = rand_range(1, 100);
    if (roll <= 25) return MOOD_FOCUS;
    if (roll <= 80) return MOOD_NORMAL;
    return MOOD_LAZY;
}

static uint8_t next_mood_state(uint8_t current) {
    uint32_t roll = rand_range(1, 100);
    if (current == MOOD_FOCUS) {
        return (roll <= 70) ? MOOD_NORMAL : MOOD_LAZY;
    }
    if (current == MOOD_LAZY) {
        return (roll <= 75) ? MOOD_NORMAL : MOOD_FOCUS;
    }
    return (roll <= 50) ? MOOD_FOCUS : MOOD_LAZY;
}

static uint32_t next_mood_duration(uint8_t state) {
    if (state == MOOD_FOCUS) return rand_quasi_gaussian(MOOD_FOCUS_MIN, MOOD_FOCUS_MAX);
    if (state == MOOD_LAZY)  return rand_quasi_gaussian(MOOD_LAZY_MIN, MOOD_LAZY_MAX);
    return rand_quasi_gaussian(MOOD_NORMAL_MIN, MOOD_NORMAL_MAX);
}

static uint16_t next_drift_scale(uint16_t current) {
    int32_t step = (int32_t)rand_range(DRIFT_STEP_MIN, DRIFT_STEP_MAX);
    bool go_up;

    if (current <= DRIFT_SCALE_MIN) {
        go_up = true;
    } else if (current >= DRIFT_SCALE_MAX) {
        go_up = false;
    } else {
        go_up = (rand_range(0, 1) == 1);
    }

    int32_t next = go_up ? ((int32_t)current + step) : ((int32_t)current - step);
    if (next < DRIFT_SCALE_MIN) next = DRIFT_SCALE_MIN;
    if (next > DRIFT_SCALE_MAX) next = DRIFT_SCALE_MAX;
    return (uint16_t)next;
}

static uint32_t next_main_wait(void) {
    uint32_t pause_pct = (mood_state == MOOD_FOCUS) ? 1  : (mood_state == MOOD_LAZY) ? 6  : MAIN_LONG_PAUSE_PCT;
    uint32_t tail_pct  = (mood_state == MOOD_FOCUS) ? 5  : (mood_state == MOOD_LAZY) ? 16 : MAIN_TAIL_CHANCE_PCT;

    if (!last_main_was_special) {
        if (rand_range(1, 100) <= pause_pct) {
            last_main_was_special = true;
            return rand_quasi_gaussian(MAIN_LONG_PAUSE_MIN, MAIN_LONG_PAUSE_MAX);
        }
    }
    last_main_was_special = false;

    uint32_t fresh   = rand_scaled_gaussian(MAIN_WAIT_MIN, MAIN_WAIT_MAX, MAIN_WAIT_HARD_MAX, effective_wait_scale());
    uint32_t wait_ms = fresh;

    if (last_main_wait_ms > 0) {
        wait_ms = (last_main_wait_ms * MAIN_WAIT_INERTIA_PCT
                 + fresh * (100 - MAIN_WAIT_INERTIA_PCT)) / 100;
    }
    last_main_wait_ms = wait_ms;

    if (rand_range(1, 100) <= tail_pct) {
        wait_ms += rand_quasi_gaussian(MAIN_TAIL_EXTRA_MIN, MAIN_TAIL_EXTRA_MAX);
    }

    if (wait_ms > MAIN_WAIT_HARD_MAX) {
        wait_ms = MAIN_WAIT_HARD_MAX - rand_range(0, 180);
    }
    return wait_ms;
}

static uint32_t next_main_hold(void) {
    uint16_t h_scale = effective_hold_scale();
    if (rand_range(1, 100) <= MAIN_LONG_HOLD_PCT) {
        return rand_scaled_gaussian(MAIN_LONG_HOLD_MIN, MAIN_LONG_HOLD_MAX, MAIN_HOLD_HARD_MAX, h_scale);
    }
    return rand_scaled_gaussian(MAIN_HOLD_MIN, MAIN_HOLD_MAX, MAIN_HOLD_HARD_MAX, h_scale);
}

static uint32_t next_main_burst_hold(bool is_last_tap) {
    uint16_t h_scale = effective_hold_scale();
    if (is_last_tap && rand_range(1, 100) <= MAIN_BURST_LAST_LONG) {
        return rand_scaled_gaussian(MAIN_HOLD_MIN, MAIN_HOLD_MAX, MAIN_HOLD_HARD_MAX, h_scale);
    }
    return rand_scaled_gaussian(MAIN_BURST_HOLD_MIN, MAIN_BURST_HOLD_MAX, MAIN_HOLD_HARD_MAX, h_scale);
}

static uint32_t next_dir_wait(void) {
    return rand_scaled_gaussian(DIR_WAIT_MIN, DIR_WAIT_MAX, DIR_WAIT_HARD_MAX, effective_act_wait_scale());
}

static uint32_t next_dir_hold(uint32_t dir_key, bool is_dtap) {
    uint32_t scaled_min = (DIR_HOLD_MIN * drift_scale_pct) / 100;
    uint32_t scaled_max = (DIR_HOLD_MAX * drift_scale_pct) / 100;

    if (scaled_max > DIR_HOLD_HARD_MAX) scaled_max = DIR_HOLD_HARD_MAX;
    if (scaled_min > scaled_max) scaled_min = scaled_max;

    bool is_correcting = ((dir_key == LEFT_KEY  && dir_balance_ms > 0) ||
                          (dir_key == RIGHT_KEY && dir_balance_ms < 0));

    if (is_correcting) {
        uint32_t diff = (uint32_t)(dir_balance_ms > 0 ? dir_balance_ms : -dir_balance_ms);
        if (diff >= DIR_MILD_DRIFT_MS) {
            uint32_t target = is_dtap ? (diff / 2) : diff;
            if (target < scaled_min) target = scaled_min;
            if (target > scaled_max) target = scaled_max;

            uint32_t low  = (target > scaled_min + DIR_BALANCE_JITTER_MS) ? (target - DIR_BALANCE_JITTER_MS) : scaled_min;
            uint32_t high = (target + DIR_BALANCE_JITTER_MS < scaled_max) ? (target + DIR_BALANCE_JITTER_MS) : scaled_max;
            return rand_quasi_gaussian(low, high);
        }
    }

    return rand_quasi_gaussian(scaled_min, scaled_max);
}

static uint32_t next_dir_dtap_2nd_hold(void) {
    return rand_drifted_gaussian(DIR_DTAP_2ND_MIN, DIR_DTAP_2ND_MAX, DIR_HOLD_HARD_MAX);
}

static uint32_t next_sub_wait(uint8_t idx) {
    if (idx == 0) {
        uint32_t scaled_min = (SUB_Q_WAIT_MIN * drift_scale_pct) / 100;
        uint32_t scaled_max = (SUB_Q_WAIT_MAX * drift_scale_pct) / 100;
        if (scaled_min < SUB_Q_WAIT_MIN) scaled_min = SUB_Q_WAIT_MIN;
        if (scaled_max > SUB_Q_WAIT_HARD_MAX) scaled_max = SUB_Q_WAIT_HARD_MAX;
        if (scaled_max < scaled_min) scaled_max = scaled_min;
        return rand_quasi_gaussian(scaled_min, scaled_max);
    }
    return rand_drifted_gaussian(SUB_WAIT_MIN, SUB_WAIT_MAX, SUB_WAIT_HARD_MAX);
}

static uint32_t next_sub_hold(void) {
    return rand_drifted_gaussian(SUB_HOLD_MIN, SUB_HOLD_MAX, SUB_HOLD_HARD_MAX);
}

static uint32_t next_jump_wait(void) {
    return rand_scaled_gaussian(JUMP_WAIT_MIN, JUMP_WAIT_MAX, JUMP_WAIT_HARD_MAX, effective_act_wait_scale());
}

static uint32_t next_jump_hold(void) {
    return rand_scaled_gaussian(JUMP_HOLD_MIN, JUMP_HOLD_MAX, JUMP_HOLD_HARD_MAX, effective_hold_scale());
}

static uint32_t next_jump_rollover(bool *is_walk_jump) {
    if (rand_range(1, 100) <= JUMP_WALK_CHANCE_PCT) {
        *is_walk_jump = true;
        return rand_drifted_gaussian(JUMP_WALK_DELAY_MIN, JUMP_WALK_DELAY_MAX, JUMP_WALK_HARD_MAX);
    }
    *is_walk_jump = false;
    return rand_drifted_gaussian(JUMP_ROLLOVER_MIN, JUMP_ROLLOVER_MAX, JUMP_ROLLOVER_HARD_MAX);
}

static uint32_t next_jump_dir_hold(uint32_t dir_key, uint32_t rollover, bool is_walk_jump) {
    bool worsens_drift = (dir_key == RIGHT_KEY && dir_balance_ms >= DIR_SOFT_DRIFT_MS) ||
                         (dir_key == LEFT_KEY  && dir_balance_ms <= -DIR_SOFT_DRIFT_MS);

    uint32_t hold_ms;
    if (!worsens_drift && (is_walk_jump || rand_range(1, 100) <= JUMP_DIR_EXT_PCT)) {
        hold_ms = rand_drifted_gaussian(JUMP_DIR_EXT_HOLD_MIN, JUMP_DIR_EXT_HOLD_MAX, JUMP_DIR_HOLD_HARD_MAX);
    } else {
        hold_ms = next_dir_hold(dir_key, false);
    }

    uint32_t min_hold = rollover + rand_range(JUMP_DIR_MARGIN_MIN, JUMP_DIR_MARGIN_MAX);
    if (hold_ms < min_hold) {
        hold_ms = min_hold;
    }
    if (hold_ms > JUMP_DIR_HOLD_HARD_MAX) {
        hold_ms = JUMP_DIR_HOLD_HARD_MAX;
    }
    return hold_ms;
}

static uint32_t next_inv_wait(void) {
    return rand_drifted_gaussian(INV_WAIT_MIN, INV_WAIT_MAX, INV_WAIT_HARD_MAX);
}

static uint32_t next_inv_open_dur(void) {
    uint32_t roll = rand_range(1, 100);
    if (roll <= INV_QUICK_PCT) {
        return rand_quasi_gaussian(INV_QUICK_MIN, INV_QUICK_MAX);
    }
    if (roll <= (INV_QUICK_PCT + INV_LONG_PCT)) {
        return rand_quasi_gaussian(INV_LONG_MIN, INV_LONG_MAX);
    }
    return rand_quasi_gaussian(INV_OPEN_MIN, INV_OPEN_MAX);
}

static uint32_t next_inv_hold(void) {
    return rand_drifted_gaussian(INV_HOLD_MIN, INV_HOLD_MAX, INV_HOLD_HARD_MAX);
}

static uint32_t next_f6_idle_wait(void) {
    return rand_quasi_gaussian(F6_IDLE_WAIT_MIN, F6_IDLE_WAIT_MAX);
}

static uint32_t next_f6_hold(void) {
    return rand_quasi_gaussian(F6_HOLD_MIN, F6_HOLD_MAX);
}

static void reset_f12_idle_watch(uint32_t now) {
    f12_idle_timer = now;
    f6_target_ms   = next_f6_idle_wait();
}

static uint32_t next_key8_wait(void) {
    return rand_quasi_gaussian(KEY8_WAIT_MIN, KEY8_WAIT_MAX);
}

static uint32_t next_key8_hold(void) {
    return rand_quasi_gaussian(KEY8_HOLD_MIN, KEY8_HOLD_MAX);
}

static uint32_t next_f10_wait(void) {
    if (!last_f10_was_skip && rand_range(1, 100) <= F10_SKIP_CHANCE_PCT) {
        last_f10_was_skip = true;
        return rand_quasi_gaussian(F10_SKIP_WAIT_MIN, F10_SKIP_WAIT_MAX);
    }
    last_f10_was_skip = false;

    uint32_t wait_ms = rand_quasi_gaussian(F10_WAIT_MIN, F10_WAIT_MAX);
    if (rand_range(1, 100) <= F10_TAIL_CHANCE_PCT) {
        wait_ms += rand_quasi_gaussian(F10_TAIL_EXTRA_MIN, F10_TAIL_EXTRA_MAX);
    }
    return wait_ms;
}

static uint32_t next_f10_hold(void) {
    return rand_quasi_gaussian(F10_HOLD_MIN, F10_HOLD_MAX);
}

static uint32_t next_f10_gap(bool same_key) {
    if (same_key) {
        return rand_quasi_gaussian(F10_GAP_SAME_MIN, F10_GAP_SAME_MAX);
    }
    uint32_t gap = rand_quasi_gaussian(F10_GAP_SWITCH_MIN, F10_GAP_SWITCH_MAX);
    if (rand_range(1, 100) <= F10_HESITATE_PCT) {
        gap += rand_quasi_gaussian(F10_HESITATE_MIN, F10_HESITATE_MAX);
    }
    return gap;
}

static void build_f10_sequence(void) {
    if (f10_ratio_runs_left == 0) {
        f10_pat_a_pct       = f10_ratio_presets[rand_range(0, F10_RATIO_PRESET_COUNT - 1)];
        f10_ratio_runs_left = (uint8_t)rand_range(1, 4);
    }
    f10_ratio_runs_left--;

    bool    use_pattern_a = (rand_range(1, 100) <= f10_pat_a_pct);
    uint8_t two_count     = (uint8_t)rand_range(2, 3);

    f10_seq_len = 0;
    for (uint8_t i = 0; i < two_count; i++) {
        f10_seq_keys[f10_seq_len++] = N2;
    }
    if (use_pattern_a) {
        f10_seq_keys[f10_seq_len++] = RIGHT;
    } else {
        f10_seq_keys[f10_seq_len++] = LEFT;
        f10_seq_keys[f10_seq_len++] = LEFT;
    }
    f10_seq_keys[f10_seq_len++] = RET;
}

static bool can_press_any_key(uint32_t now) {
    return TIMER_DIFF_32(now, last_any_press_timer) >= current_key_gap_ms;
}

static void mark_key_pressed(uint32_t now) {
    last_any_press_timer = now;
    current_key_gap_ms   = rand_range(GLOBAL_KEY_GAP_MIN, GLOBAL_KEY_GAP_MAX);
}

static bool any_sub_key_pressed(void) {
    for (uint8_t i = 0; i < SUB_KEY_COUNT; i++) {
        if (sub_pressed[i]) return true;
    }
    return false;
}

static bool is_sub_retrying(void) {
    for (uint8_t i = 0; i < SUB_KEY_COUNT; i++) {
        if (sub_pressed[i] && sub_retry_pending[i]) return true;
    }
    return false;
}

static void on_main_key_pressed(uint32_t now) {
    if (dir_pressed && !dir_blocked_by_main) {
        dir_moved_ms       += TIMER_DIFF_32(now, dir_seg_start);
        dir_blocked_by_main = true;
    }
    for (uint8_t i = 0; i < SUB_KEY_COUNT; i++) {
        if (sub_pressed[i]) {
            sub_overlapped[i] = true;
        }
    }
}

static void on_main_key_released(uint32_t now) {
    if (dir_pressed && dir_blocked_by_main) {
        dir_seg_start       = now;
        dir_blocked_by_main = false;
    }
}

static uint32_t pick_balanced_direction(void) {
    uint32_t right_chance = 50;

    if (dir_balance_ms >= DIR_HARD_DRIFT_MS) {
        return LEFT_KEY;
    } else if (dir_balance_ms <= -DIR_HARD_DRIFT_MS) {
        return RIGHT_KEY;
    } else if (dir_balance_ms >= DIR_SOFT_DRIFT_MS) {
        right_chance = 18;
    } else if (dir_balance_ms <= -DIR_SOFT_DRIFT_MS) {
        right_chance = 82;
    } else if (dir_balance_ms >= DIR_MILD_DRIFT_MS) {
        right_chance = 38;
    } else if (dir_balance_ms <= -DIR_MILD_DRIFT_MS) {
        right_chance = 62;
    }

    return (rand_range(1, 100) <= right_chance) ? RIGHT_KEY : LEFT_KEY;
}

static void start_dir_key(uint32_t key, uint32_t hold_ms, uint32_t now) {
    current_dir_key     = key;
    register_code(current_dir_key);
    mark_key_pressed(now);
    dir_pressed         = true;
    dir_timer           = now;
    dir_target_ms       = hold_ms;
    dir_moved_ms        = 0;
    dir_seg_start       = now;
    dir_blocked_by_main = false;
    dir_to_main_gap_ms  = rand_range(DIR_TO_MAIN_GAP_MIN, DIR_TO_MAIN_GAP_MAX);
}

static void release_dir_key(uint32_t now) {
    if (!dir_pressed) return;

    if (!dir_blocked_by_main) {
        dir_moved_ms += TIMER_DIFF_32(now, dir_seg_start);
    }
    uint32_t actual_hold = dir_moved_ms;
    if (actual_hold > JUMP_DIR_HOLD_HARD_MAX) {
        actual_hold = JUMP_DIR_HOLD_HARD_MAX;
    }
    if (current_dir_key == RIGHT_KEY) {
        dir_balance_ms += (int32_t)actual_hold;
    } else {
        dir_balance_ms -= (int32_t)actual_hold;
    }

    unregister_code(current_dir_key);
    mark_key_pressed(now);
    dir_pressed         = false;
    dir_blocked_by_main = false;
    dir_moved_ms        = 0;
    dir_timer           = now;

    if (dir_taps_left > 0) {
        dir_target_ms = rand_quasi_gaussian(DIR_DTAP_GAP_MIN, DIR_DTAP_GAP_MAX);
    } else {
        dir_target_ms = next_dir_wait();
    }
}

static uint32_t next_rt_wait(void) {
    return rand_drifted_gaussian(DIR_RT_WAIT_MIN, DIR_RT_WAIT_MAX, DIR_RT_WAIT_HARD_MAX);
}

static uint32_t next_rt_ret_hold(uint8_t taps_after_this) {
    uint32_t target = (taps_after_this > 0) ? (rt_out_total_ms / 2) : rt_out_total_ms;
    if (target < DIR_RT_HOLD_MIN)     target = DIR_RT_HOLD_MIN;
    if (target > DIR_RT_RET_HARD_MAX) target = DIR_RT_RET_HARD_MAX;

    uint32_t low  = (target > DIR_RT_HOLD_MIN + DIR_RT_JITTER_MS) ? (target - DIR_RT_JITTER_MS) : DIR_RT_HOLD_MIN;
    uint32_t high = (target + DIR_RT_JITTER_MS < DIR_RT_RET_HARD_MAX) ? (target + DIR_RT_JITTER_MS) : DIR_RT_RET_HARD_MAX;
    if (low > high) low = high;
    return rand_quasi_gaussian(low, high);
}

static bool is_rt_busy(void) {
    return rt_pressed || rt_stage == 1 || rt_stage == 3;
}

static void release_all_macro_keys(uint32_t now) {
    if (main_pressed) {
        unregister_code(MAIN_KEY);
        main_pressed   = false;
        main_taps_left = 0;
        main_timer     = now;
        main_target_ms = next_main_wait();
    } else if (main_taps_left > 0) {
        main_taps_left = 0;
        main_timer     = now;
        main_target_ms = next_main_wait();
    }
    if (dir_pressed) {
        dir_taps_left = 0;
        release_dir_key(now);
    } else if (dir_taps_left > 0) {
        dir_taps_left = 0;
        dir_timer     = now;
        dir_target_ms = next_dir_wait();
    }
    if (rt_pressed) {
        uint32_t actual_hold = TIMER_DIFF_32(now, rt_timer);
        if (actual_hold > DIR_RT_RET_HARD_MAX) {
            actual_hold = DIR_RT_RET_HARD_MAX;
        }
        if (rt_dir_key == RIGHT_KEY) {
            dir_balance_ms += (int32_t)actual_hold;
        } else {
            dir_balance_ms -= (int32_t)actual_hold;
        }
        unregister_code(rt_dir_key);
        rt_pressed = false;
    }
    if (rt_stage != 0) {
        rt_stage        = 0;
        rt_taps_left    = 0;
        rt_out_total_ms = 0;
        rt_timer        = now;
        rt_target_ms    = next_rt_wait();
    }
    for (uint8_t i = 0; i < SUB_KEY_COUNT; i++) {
        if (sub_pressed[i]) {
            unregister_code(sub_keys[i]);
            sub_pressed[i]       = false;
            sub_overlapped[i]    = false;
            sub_retry_pending[i] = false;
            sub_timer[i]         = now;
            sub_target_ms[i]     = next_sub_wait(i);
        } else if (sub_retry_pending[i]) {
            sub_overlapped[i]    = false;
            sub_retry_pending[i] = false;
            sub_timer[i]         = now;
            sub_target_ms[i]     = next_sub_wait(i);
        }
    }
    if (jump_pressed) {
        unregister_code(JUMP_KEY);
        jump_pressed   = false;
        jump_after_dir = false;
        jump_timer     = now;
        jump_target_ms = next_jump_wait();
    } else if (jump_after_dir) {
        jump_after_dir = false;
        jump_timer     = now;
        jump_target_ms = next_jump_wait();
    }
    if (inv_pressed) {
        unregister_code(INV_KEY);
        inv_preparing = false;
        inv_pressed   = false;
        inv_open      = false;
        inv_timer     = now;
        inv_target_ms = next_inv_wait();
    } else if (inv_preparing || inv_open) {
        inv_preparing = false;
        inv_open      = false;
        inv_timer     = now;
        inv_target_ms = next_inv_wait();
    }
    if (f6_pressed) {
        unregister_code(F6_IDLE_KEY);
        f6_pressed = false;
    }
}

static void cancel_f10_sequence(uint32_t now) {
    if (f10_seq_pressed && f10_seq_idx < f10_seq_len) {
        unregister_code(f10_seq_keys[f10_seq_idx]);
        mark_key_pressed(now);
    }
    f10_preparing   = false;
    f10_seq_pressed = false;
    f10_seq_running = false;
    f10_seq_idx     = 0;
    f10_timer       = now;
    f10_target_ms   = next_f10_wait();
}

static void stop_all_macros(uint32_t now) {
    macro_active  = false;
    manual_paused = false;
    release_all_macro_keys(now);

    if (f11_active || key8_pressed) {
        f11_active = false;
        if (key8_pressed) {
            unregister_code(KEY8_TARGET);
            key8_pressed = false;
        }
    }

    if (f10_active || f10_seq_running || f10_preparing) {
        f10_active          = false;
        f10_manual_cooldown = false;
        cancel_f10_sequence(now);
    }
    update_macro_leds(now);
}

// =========================================================================
// [4] ZMK 이벤트 리스너 (물리 키 홀드 추적 + F10/F11/F12 토글 + Ctrl 리셋)
// =========================================================================
static int custom_macro_listener(const zmk_event_t *eh) {
    // 1) 물리 스위치 눌림/뗌 추적 (인덱스 0~76 실제 키만 반영, 77~81 스위치/충전 핀 제외)
    const struct zmk_position_state_changed *pos_ev = as_zmk_position_state_changed(eh);
    if (pos_ev != NULL) {
        uint32_t pos = pos_ev->position;
        if (pos < PHYS_KEY_POS_LIMIT) {
            if (pos_ev->state) {
                phys_held_mask[pos >> 5] |= (1UL << (pos & 31U));
            } else {
                phys_held_mask[pos >> 5] &= ~(1UL << (pos & 31U));
            }
        }
        return ZMK_EV_EVENT_BUBBLE;
    }

    // 2) 키코드 이벤트 처리
    const struct zmk_keycode_state_changed *ev = as_zmk_keycode_state_changed(eh);
    if (ev == NULL || macro_sending) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    bool pressed = ev->state;
    if (pressed) {
        mix_entropy();
    }

    // F10 + F12 2키 동시 2초 홀드 PC 종료 감지 (2KRO 고스팅 방지)
    if (ev_matches(ev, F10_TOGGLE_KEY) || ev_matches(ev, TOGGLE_KEY)) {
        if (ev_matches(ev, F10_TOGGLE_KEY)) f10_held = pressed;
        if (ev_matches(ev, TOGGLE_KEY))     f12_held = pressed;

        if (f10_held && f12_held) {
            if (!pwr_arming && !pwr_sent) {
                uint32_t now  = timer_read32();
                pwr_arming    = true;
                pwr_arm_timer = now;
                stop_all_macros(now);
                ensure_macro_tick_running();
            }
            return ZMK_EV_EVENT_HANDLED;
        } else {
            pwr_arming = false;
            if (!f10_held && !f12_held) {
                pwr_sent = false;
            }
            update_macro_leds(timer_read32());
        }
    }

    // [F10 독립 시퀀스 토글]
    if (ev_matches(ev, F10_TOGGLE_KEY)) {
        if (pressed && !f12_held) {
            uint32_t now        = timer_read32();
            f10_active          = !f10_active;
            f10_manual_cooldown = false;

            if (f10_active) {
                f10_preparing        = false;
                f10_seq_running      = false;
                f10_seq_pressed      = false;
                f10_skip_next_pregap = true;
                last_f10_was_skip    = false;
                f10_seq_idx          = 0;
                f10_ratio_runs_left  = 0;
                f10_timer            = now;
                f10_target_ms        = rand_range(200, 320);
                if (!macro_active && !f11_active) {
                    last_any_press_timer = now;
                    current_key_gap_ms   = rand_range(GLOBAL_KEY_GAP_MIN, GLOBAL_KEY_GAP_MAX);
                }
                update_macro_leds(now);
                ensure_macro_tick_running();
            } else {
                cancel_f10_sequence(now);
                update_macro_leds(now);
            }
        }
        return ZMK_EV_EVENT_HANDLED;
    }

    // [F12 메인 매크로 토글]
    if (ev_matches(ev, TOGGLE_KEY)) {
        if (pressed && !f10_held) {
            uint32_t now  = timer_read32();
            macro_active  = !macro_active;
            manual_paused = false;

            if (macro_active) {
                drift_timer     = now;
                drift_interval  = rand_range(DRIFT_INTERVAL_MIN, DRIFT_INTERVAL_MAX);
                drift_scale_pct = (uint16_t)rand_quasi_gaussian(DRIFT_SCALE_MIN, DRIFT_SCALE_MAX);

                mood_state      = pick_initial_mood();
                mood_timer      = now;
                mood_target_ms  = next_mood_duration(mood_state);

                rt_stage        = 0;
                rt_pressed      = false;
                rt_taps_left    = 0;
                rt_out_total_ms = 0;
                rt_timer        = now;
                rt_target_ms    = rand_range(120000, DIR_RT_WAIT_MAX);

                if (!f11_active && !f10_active) {
                    last_any_press_timer = now;
                    current_key_gap_ms   = rand_range(GLOBAL_KEY_GAP_MIN, GLOBAL_KEY_GAP_MAX);
                }

                main_pressed          = false;
                main_taps_left        = 0;
                main_timer            = now;
                main_target_ms        = rand_range(500, 1900);
                last_main_wait_ms     = 0;
                last_main_was_special = false;

                dir_pressed         = false;
                dir_taps_left       = 0;
                last_dir_was_dtap   = false;
                dir_balance_ms      = 0;
                dir_moved_ms        = 0;
                dir_blocked_by_main = false;
                dir_timer           = now;
                dir_target_ms       = rand_range(6000, DIR_WAIT_MAX);

                for (uint8_t i = 0; i < SUB_KEY_COUNT; i++) {
                    sub_pressed[i]       = false;
                    sub_overlapped[i]    = false;
                    sub_retry_pending[i] = false;
                    sub_timer[i]         = now;
                    sub_target_ms[i]     = (i == 0)
                                         ? rand_range(15000, SUB_Q_WAIT_MAX)
                                         : rand_range(25000, SUB_WAIT_MAX);
                }

                jump_pressed   = false;
                jump_after_dir = false;
                jump_timer     = now;
                jump_target_ms = rand_range(15000, JUMP_WAIT_MAX);

                inv_preparing  = false;
                inv_pressed    = false;
                inv_open       = false;
                inv_timer      = now;
                inv_target_ms  = rand_range(240000, INV_WAIT_MAX);

                f6_pressed     = false;
                reset_f12_idle_watch(now);
                update_macro_leds(now);
                ensure_macro_tick_running();
            } else {
                release_all_macro_keys(now);
                update_macro_leds(now);
            }
        }
        return ZMK_EV_EVENT_HANDLED;
    }

    // [F11 독립 타이머 토글]
    if (ev_matches(ev, F11_TOGGLE_KEY)) {
        if (pressed) {
            uint32_t now = timer_read32();
            f11_active   = !f11_active;

            if (f11_active) {
                key8_pressed   = false;
                key8_timer     = now;
                key8_target_ms = rand_range(200, 320);
                if (!macro_active && !f10_active) {
                    last_any_press_timer = now;
                    current_key_gap_ms   = rand_range(GLOBAL_KEY_GAP_MIN, GLOBAL_KEY_GAP_MAX);
                }
                update_macro_leds(now);
                ensure_macro_tick_running();
            } else {
                if (key8_pressed) {
                    unregister_code(KEY8_TARGET);
                    mark_key_pressed(now);
                    key8_pressed = false;
                }
                update_macro_leds(now);
            }
        }
        return ZMK_EV_EVENT_HANDLED;
    }

    // 수동 입력 감지 시 F12 일시정지, 좌·우 Ctrl 입력 시에만 17분 타이머 리셋, F10 시퀀스 취소
    if (macro_active || f10_active) {
        uint32_t now = timer_read32();

        if (macro_active) {
            if (ev_matches(ev, LCTRL) || ev_matches(ev, RCTRL)) {
                reset_f12_idle_watch(now);
            }
            if (pressed) {
                if (!manual_paused) {
                    release_all_macro_keys(now);
                    pause_start_timer = now;
                }
                manual_paused       = true;
                manual_pause_timer  = now;
                manual_pause_target = rand_range(MANUAL_PAUSE_MIN, MANUAL_PAUSE_MAX);
            } else if (manual_paused) {
                manual_pause_timer  = now;
                manual_pause_target = rand_range(MANUAL_PAUSE_MIN, MANUAL_PAUSE_MAX);
            }
        }

        if (f10_active) {
            if (pressed) {
                if (f10_seq_running || f10_preparing) {
                    cancel_f10_sequence(now);
                }
                f10_manual_cooldown = true;
                f10_manual_timer    = now;
                f10_manual_target   = rand_range(MANUAL_PAUSE_MIN, MANUAL_PAUSE_MAX);
            } else if (f10_manual_cooldown) {
                f10_manual_timer    = now;
                f10_manual_target   = rand_range(MANUAL_PAUSE_MIN, MANUAL_PAUSE_MAX);
            }
        }
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(custom_macro, custom_macro_listener);
ZMK_SUBSCRIPTION(custom_macro, zmk_position_state_changed);
ZMK_SUBSCRIPTION(custom_macro, zmk_keycode_state_changed);

// =========================================================================
// [5] 매크로 실행 루프 (ON: 1ms 주기 / OFF: 500ms 주기 LED 강제 소등)
// =========================================================================
static void macro_tick(void) {
    uint32_t now = timer_read32();

    // 비차단 PC 종료 신호 송신
    if (pwr_pressed) {
        if (TIMER_DIFF_32(now, pwr_pulse_timer) >= PWR_PULSE_MS) {
            unregister_code(K_PWR);
            pwr_pressed = false;
        }
        return;
    }

    if (pwr_arming) {
        if (TIMER_DIFF_32(now, pwr_arm_timer) >= PWR_HOLD_MS) {
            pwr_arming      = false;
            pwr_sent        = true;
            pwr_pressed     = true;
            pwr_pulse_timer = now;
            register_code(K_PWR);
        }
        return;
    }

    if (!macro_active && !f11_active && !f10_active) return;

    // [F12 메인 매크로 영역]
    if (macro_active) {
        bool f12_paused_now = false;

        if (manual_paused) {
            if (is_any_physical_key_held()) {
                manual_pause_timer = now;
                f12_paused_now = true;
            } else if (TIMER_DIFF_32(now, manual_pause_timer) >= manual_pause_target) {
                uint32_t paused_dur = TIMER_DIFF_32(now, pause_start_timer);
                manual_paused       = false;
                mark_key_pressed(now);

                drift_timer += paused_dur;
                mood_timer  += paused_dur;
                main_timer  += paused_dur;
                dir_timer   += paused_dur;
                rt_timer    += paused_dur;
                for (uint8_t i = 0; i < SUB_KEY_COUNT; i++) {
                    sub_timer[i] += paused_dur;
                }
                jump_timer += paused_dur;
                inv_timer  += paused_dur;
            } else {
                f12_paused_now = true;
            }
        }

        if (!f12_paused_now) {
            // 1. 장기 피로도 드리프트 완만 갱신
            if (TIMER_DIFF_32(now, drift_timer) >= drift_interval) {
                drift_timer     = now;
                drift_interval  = rand_range(DRIFT_INTERVAL_MIN, DRIFT_INTERVAL_MAX);
                drift_scale_pct = next_drift_scale(drift_scale_pct);
            }

            // 1-2. 집중 / 보통 / 딴짓 3단계 리듬 모드 전환
            if (TIMER_DIFF_32(now, mood_timer) >= mood_target_ms) {
                mood_state     = next_mood_state(mood_state);
                mood_timer     = now;
                mood_target_ms = next_mood_duration(mood_state);
            }

            // 2. 메인 액션 키 (스페이스바: 단타/장타 + 2·3연타 + 방향키->스페이스 겹침 허용)
            if (TIMER_DIFF_32(now, main_timer) >= main_target_ms) {
                if (!main_pressed) {
                    if (main_taps_left > 0) {
                        if (!jump_pressed && !jump_after_dir && !inv_pressed && !inv_preparing && !f6_pressed && !key8_pressed && !f10_seq_running && !f10_preparing && !is_rt_busy() && dir_taps_left == 0 && !is_sub_retrying()) {
                            main_taps_left--;
                            register_code(MAIN_KEY);
                            mark_key_pressed(now);
                            on_main_key_pressed(now);
                            main_pressed   = true;
                            main_timer     = now;
                            main_target_ms = next_main_burst_hold(main_taps_left == 0);
                        }
                    } else {
                        bool gap_ok = (dir_pressed && !any_sub_key_pressed())
                                    ? (TIMER_DIFF_32(now, dir_timer) >= dir_to_main_gap_ms)
                                    : can_press_any_key(now);

                        if (!jump_pressed && !jump_after_dir && !inv_pressed && !inv_preparing && !f6_pressed && !key8_pressed && !f10_seq_running && !f10_preparing && !is_rt_busy() && dir_taps_left == 0 && !is_sub_retrying() && gap_ok) {
                            uint32_t burst_pct = (mood_state == MOOD_FOCUS) ? 14 : (mood_state == MOOD_LAZY) ? 3 : MAIN_BURST_PCT;
                            bool     do_burst  = (!last_main_was_special && rand_range(1, 100) <= burst_pct);

                            register_code(MAIN_KEY);
                            mark_key_pressed(now);
                            on_main_key_pressed(now);
                            main_pressed = true;
                            main_timer   = now;

                            if (do_burst) {
                                last_main_was_special = true;
                                main_taps_left        = (rand_range(1, 100) <= MAIN_BURST_TRIPLE_PCT) ? 2 : 1;
                                main_target_ms        = next_main_burst_hold(false);
                            } else {
                                main_taps_left = 0;
                                main_target_ms = next_main_hold();
                            }
                        }
                    }
                } else {
                    unregister_code(MAIN_KEY);
                    mark_key_pressed(now);
                    on_main_key_released(now);
                    main_pressed = false;
                    main_timer   = now;
                    if (main_taps_left > 0) {
                        main_target_ms = rand_quasi_gaussian(MAIN_BURST_GAP_MIN, MAIN_BURST_GAP_MAX);
                    } else {
                        main_target_ms = next_main_wait();
                    }
                }
            }

            // 3. 좌·우 방향키 (Space->방향키 차단, 방향키->Space 겹침 구간 위치 계산 제외)
            if (TIMER_DIFF_32(now, dir_timer) >= dir_target_ms) {
                if (!dir_pressed) {
                    if (dir_taps_left > 0) {
                        if (!main_pressed && main_taps_left == 0 && !jump_pressed && !jump_after_dir && !inv_pressed && !inv_preparing && !f6_pressed && !key8_pressed && !f10_seq_running && !f10_preparing && rt_stage == 0) {
                            dir_taps_left--;
                            start_dir_key(current_dir_key, next_dir_dtap_2nd_hold(), now);
                        }
                    } else if (!main_pressed && main_taps_left == 0 && !jump_pressed && !jump_after_dir && !inv_pressed && !inv_preparing && !f6_pressed && !key8_pressed && !f10_seq_running && !f10_preparing && rt_stage == 0 && can_press_any_key(now)) {
                        uint32_t picked_dir = pick_balanced_direction();

                        bool worsens_drift = (picked_dir == RIGHT_KEY && dir_balance_ms >= DIR_SOFT_DRIFT_MS) ||
                                             (picked_dir == LEFT_KEY  && dir_balance_ms <= -DIR_SOFT_DRIFT_MS);
                        bool do_dtap = (!last_dir_was_dtap && !worsens_drift &&
                                        rand_range(1, 100) <= DIR_DTAP_CHANCE_PCT);

                        dir_taps_left     = do_dtap ? 1 : 0;
                        last_dir_was_dtap = do_dtap;

                        start_dir_key(picked_dir, next_dir_hold(picked_dir, do_dtap), now);
                    }
                } else {
                    release_dir_key(now);
                }
            }

            // 3-2. 짧은 좌우 왕복 이동 패턴
            if (TIMER_DIFF_32(now, rt_timer) >= rt_target_ms) {
                if (rt_stage == 0) {
                    if (!main_pressed && main_taps_left == 0 && !dir_pressed && dir_taps_left == 0 && !any_sub_key_pressed() && !jump_pressed && !jump_after_dir && !inv_pressed && !inv_preparing && !f6_pressed && !key8_pressed && !f10_seq_running && !f10_preparing && can_press_any_key(now)) {
                        rt_dir_key      = pick_balanced_direction();
                        rt_out_total_ms = 0;
                        rt_taps_left    = 1;
                        register_code(rt_dir_key);
                        mark_key_pressed(now);
                        rt_pressed   = true;
                        rt_stage     = 1;
                        rt_timer     = now;
                        rt_target_ms = rand_scaled_gaussian(DIR_RT_HOLD_MIN, DIR_RT_HOLD_MAX, DIR_HOLD_HARD_MAX, effective_hold_scale());
                    }
                } else if (rt_stage == 1) {
                    if (rt_pressed) {
                        uint32_t actual_hold = TIMER_DIFF_32(now, rt_timer);
                        if (actual_hold > DIR_HOLD_HARD_MAX) actual_hold = DIR_HOLD_HARD_MAX;
                        if (rt_dir_key == RIGHT_KEY) dir_balance_ms += (int32_t)actual_hold;
                        else                         dir_balance_ms -= (int32_t)actual_hold;
                        rt_out_total_ms += actual_hold;

                        unregister_code(rt_dir_key);
                        mark_key_pressed(now);
                        rt_pressed = false;
                        rt_timer   = now;

                        if (rt_taps_left > 0) {
                            rt_target_ms = rand_quasi_gaussian(DIR_RT_GAP_MIN, DIR_RT_GAP_MAX);
                        } else {
                            rt_stage     = 2;
                            rt_target_ms = rand_quasi_gaussian(DIR_RT_TURN_MIN, DIR_RT_TURN_MAX);
                        }
                    } else if (!main_pressed && main_taps_left == 0 && !dir_pressed && !any_sub_key_pressed() && !jump_pressed && !jump_after_dir && !inv_pressed && !inv_preparing && !f6_pressed && !key8_pressed && !f10_seq_running && !f10_preparing) {
                        rt_taps_left--;
                        register_code(rt_dir_key);
                        mark_key_pressed(now);
                        rt_pressed   = true;
                        rt_timer     = now;
                        rt_target_ms = rand_scaled_gaussian(DIR_RT_HOLD_MIN, DIR_RT_HOLD_MAX, DIR_HOLD_HARD_MAX, effective_hold_scale());
                    }
                } else if (rt_stage == 2) {
                    if (!main_pressed && main_taps_left == 0 && !dir_pressed && dir_taps_left == 0 && !any_sub_key_pressed() && !jump_pressed && !jump_after_dir && !inv_pressed && !inv_preparing && !f6_pressed && !key8_pressed && !f10_seq_running && !f10_preparing && can_press_any_key(now)) {
                        rt_dir_key          = (rt_dir_key == RIGHT_KEY) ? LEFT_KEY : RIGHT_KEY;
                        bool one_tap_return = (rt_out_total_ms <= 380 && rand_range(1, 100) <= 30);
                        rt_taps_left        = one_tap_return ? 0 : 1;

                        register_code(rt_dir_key);
                        mark_key_pressed(now);
                        rt_pressed   = true;
                        rt_stage     = 3;
                        rt_timer     = now;
                        rt_target_ms = next_rt_ret_hold(rt_taps_left);
                    }
                } else if (rt_stage == 3) {
                    if (rt_pressed) {
                        uint32_t actual_hold = TIMER_DIFF_32(now, rt_timer);
                        if (actual_hold > DIR_RT_RET_HARD_MAX) actual_hold = DIR_RT_RET_HARD_MAX;
                        if (rt_dir_key == RIGHT_KEY) dir_balance_ms += (int32_t)actual_hold;
                        else                         dir_balance_ms -= (int32_t)actual_hold;

                        unregister_code(rt_dir_key);
                        mark_key_pressed(now);
                        rt_pressed = false;
                        rt_timer   = now;

                        if (rt_taps_left > 0) {
                            rt_out_total_ms = (rt_out_total_ms > actual_hold) ? (rt_out_total_ms - actual_hold) : DIR_RT_HOLD_MIN;
                            rt_target_ms    = rand_quasi_gaussian(DIR_RT_GAP_MIN, DIR_RT_GAP_MAX);
                        } else {
                            rt_stage      = 0;
                            rt_target_ms  = next_rt_wait();
                            dir_timer     = now;
                            dir_target_ms = next_dir_wait();
                        }
                    } else if (!main_pressed && main_taps_left == 0 && !dir_pressed && !any_sub_key_pressed() && !jump_pressed && !jump_after_dir && !inv_pressed && !inv_preparing && !f6_pressed && !key8_pressed && !f10_seq_running && !f10_preparing) {
                        rt_taps_left--;
                        register_code(rt_dir_key);
                        mark_key_pressed(now);
                        rt_pressed   = true;
                        rt_timer     = now;
                        rt_target_ms = next_rt_ret_hold(0);
                    }
                }
            }

            // 4. Q(60~80초), W/E/R(2~3분) 간헐적 입력 (스페이스 겹침 시 1회 단독 재입력)
            for (uint8_t i = 0; i < SUB_KEY_COUNT; i++) {
                if (TIMER_DIFF_32(now, sub_timer[i]) >= sub_target_ms[i]) {
                    if (!sub_pressed[i]) {
                        if (!main_pressed && main_taps_left == 0 && !dir_pressed && dir_taps_left == 0 && !any_sub_key_pressed() && !jump_pressed && !jump_after_dir && !inv_pressed && !inv_preparing && !f6_pressed && !key8_pressed && !f10_seq_running && !f10_preparing && !is_rt_busy() && can_press_any_key(now)) {
                            register_code(sub_keys[i]);
                            mark_key_pressed(now);
                            sub_pressed[i]    = true;
                            sub_overlapped[i] = false;
                            sub_timer[i]      = now;
                            sub_target_ms[i]  = next_sub_hold();
                        }
                    } else {
                        unregister_code(sub_keys[i]);
                        mark_key_pressed(now);
                        sub_pressed[i] = false;
                        sub_timer[i]   = now;
                        if (sub_overlapped[i] && !sub_retry_pending[i]) {
                            sub_overlapped[i]    = false;
                            sub_retry_pending[i] = true;
                            sub_target_ms[i]     = rand_quasi_gaussian(SUB_RETRY_GAP_MIN, SUB_RETRY_GAP_MAX);
                        } else {
                            sub_overlapped[i]    = false;
                            sub_retry_pending[i] = false;
                            sub_target_ms[i]     = next_sub_wait(i);
                        }
                    }
                }
            }

            // 5. 점프 (왼쪽 Alt: 방향키 선입력 롤오버 이원화 + 릴리즈 분산)
            if (TIMER_DIFF_32(now, jump_timer) >= jump_target_ms) {
                if (jump_after_dir) {
                    if (!main_pressed && main_taps_left == 0 && !any_sub_key_pressed() && !inv_pressed && !inv_preparing && !f6_pressed && !key8_pressed && !f10_seq_running && !f10_preparing && rt_stage == 0) {
                        jump_after_dir = false;
                        register_code(JUMP_KEY);
                        mark_key_pressed(now);
                        jump_pressed   = true;
                        jump_timer     = now;
                        jump_target_ms = next_jump_hold();
                    }
                } else if (!jump_pressed) {
                    if (!main_pressed && main_taps_left == 0 && !dir_pressed && dir_taps_left == 0 && !any_sub_key_pressed() && !inv_pressed && !inv_preparing && !f6_pressed && !key8_pressed && !f10_seq_running && !f10_preparing && rt_stage == 0 && can_press_any_key(now)) {
                        if (rand_range(1, 100) <= JUMP_WITH_DIR_PCT) {
                            bool     is_walk_jump = false;
                            uint32_t rollover     = next_jump_rollover(&is_walk_jump);
                            uint32_t picked_dir   = pick_balanced_direction();
                            dir_taps_left         = 0;
                            last_dir_was_dtap     = false;

                            start_dir_key(picked_dir, next_jump_dir_hold(picked_dir, rollover, is_walk_jump), now);

                            jump_after_dir = true;
                            jump_timer     = now;
                            jump_target_ms = rollover;
                        } else {
                            register_code(JUMP_KEY);
                            mark_key_pressed(now);
                            jump_pressed   = true;
                            jump_timer     = now;
                            jump_target_ms = next_jump_hold();
                        }
                    }
                } else {
                    unregister_code(JUMP_KEY);
                    mark_key_pressed(now);
                    jump_pressed   = false;
                    jump_timer     = now;
                    jump_target_ms = next_jump_wait();
                }
            }

            // 6. 인벤토리(I) 간헐적 열기/닫기
            if (TIMER_DIFF_32(now, inv_timer) >= inv_target_ms) {
                if (inv_preparing) {
                    if (!is_any_physical_key_held()) {
                        inv_preparing = false;
                        register_code(INV_KEY);
                        mark_key_pressed(now);
                        inv_pressed   = true;
                        inv_timer     = now;
                        inv_target_ms = next_inv_hold();
                    }
                } else if (!inv_pressed) {
                    if (!main_pressed && main_taps_left == 0 && !dir_pressed && dir_taps_left == 0 && !any_sub_key_pressed() && !jump_pressed && !jump_after_dir && !f6_pressed && !key8_pressed && !f10_seq_running && !f10_preparing && !is_rt_busy() && can_press_any_key(now)) {
                        if (!inv_open) {
                            inv_preparing = true;
                            inv_timer     = now;
                            inv_target_ms = rand_quasi_gaussian(INV_PRE_GAP_MIN, INV_PRE_GAP_MAX);
                        } else {
                            register_code(INV_KEY);
                            mark_key_pressed(now);
                            inv_pressed   = true;
                            inv_timer     = now;
                            inv_target_ms = next_inv_hold();
                        }
                    }
                } else {
                    unregister_code(INV_KEY);
                    inv_pressed          = false;
                    inv_timer            = now;
                    last_any_press_timer = now;
                    current_key_gap_ms   = rand_quasi_gaussian(INV_POST_GAP_MIN, INV_POST_GAP_MAX);
                    if (!inv_open) {
                        inv_open      = true;
                        inv_target_ms = next_inv_open_dur();
                    } else {
                        inv_open      = false;
                        inv_target_ms = next_inv_wait();
                    }
                }
            }

            // 7. 무입력 타이머 만료 시 F6 1회 입력 후 전체 매크로 정지
            if (!f6_pressed) {
                if (TIMER_DIFF_32(now, f12_idle_timer) >= f6_target_ms) {
                    if (!is_any_physical_key_held() && !main_pressed && main_taps_left == 0 && !dir_pressed && dir_taps_left == 0 && !any_sub_key_pressed() && !jump_pressed && !jump_after_dir && !inv_pressed && !inv_preparing && !key8_pressed && !f10_seq_running && !f10_preparing && !is_rt_busy() && can_press_any_key(now)) {
                        register_code(F6_IDLE_KEY);
                        mark_key_pressed(now);
                        f6_pressed     = true;
                        f6_hold_timer  = now;
                        f6_hold_target = next_f6_hold();
                    }
                }
            } else if (TIMER_DIFF_32(now, f6_hold_timer) >= f6_hold_target) {
                unregister_code(F6_IDLE_KEY);
                mark_key_pressed(now);
                f6_pressed = false;
                stop_all_macros(now);
                return;
            }
        }
    }

    // [F11 독립 타이머 영역]
    if (f11_active) {
        if (TIMER_DIFF_32(now, key8_timer) >= key8_target_ms) {
            if (!key8_pressed) {
                if (!manual_paused && !is_any_physical_key_held() && !main_pressed && main_taps_left == 0 && !dir_pressed && dir_taps_left == 0 && !any_sub_key_pressed() && !jump_pressed && !jump_after_dir && !inv_pressed && !inv_preparing && !f6_pressed && !f10_seq_running && !f10_preparing && !is_rt_busy() && can_press_any_key(now)) {
                    register_code(KEY8_TARGET);
                    mark_key_pressed(now);
                    key8_pressed   = true;
                    key8_timer     = now;
                    key8_target_ms = next_key8_hold();
                }
            } else {
                unregister_code(KEY8_TARGET);
                mark_key_pressed(now);
                key8_pressed   = false;
                key8_timer     = now;
                key8_target_ms = next_key8_wait();
            }
        }
    }

    // [F10 독립 시퀀스 영역]
    if (f10_active) {
        if (f10_manual_cooldown) {
            if (is_any_physical_key_held()) {
                f10_manual_timer = now;
            } else if (TIMER_DIFF_32(now, f10_manual_timer) >= f10_manual_target) {
                f10_manual_cooldown = false;
            }
        }

        if (!f10_seq_running && !f10_preparing) {
            if (TIMER_DIFF_32(now, f10_timer) >= f10_target_ms) {
                if (!f10_manual_cooldown && !is_any_physical_key_held() && !main_pressed && main_taps_left == 0 && !dir_pressed && dir_taps_left == 0 && !any_sub_key_pressed() && !jump_pressed && !jump_after_dir && !inv_pressed && !inv_preparing && !inv_open && !f6_pressed && !key8_pressed && rt_stage == 0 && can_press_any_key(now)) {
                    if (f10_skip_next_pregap) {
                        f10_skip_next_pregap = false;
                        build_f10_sequence();
                        f10_seq_running = true;
                        f10_seq_idx     = 0;
                        register_code(f10_seq_keys[0]);
                        mark_key_pressed(now);
                        f10_seq_pressed = true;
                        f10_timer       = now;
                        f10_target_ms   = next_f10_hold();
                    } else {
                        f10_preparing = true;
                        f10_timer     = now;
                        f10_target_ms = rand_quasi_gaussian(F10_PRE_GAP_MIN, F10_PRE_GAP_MAX);
                    }
                }
            }
        } else if (f10_preparing) {
            if (TIMER_DIFF_32(now, f10_timer) >= f10_target_ms) {
                if (!f10_manual_cooldown && !is_any_physical_key_held()) {
                    f10_preparing = false;
                    build_f10_sequence();
                    f10_seq_running = true;
                    f10_seq_idx     = 0;
                    register_code(f10_seq_keys[0]);
                    mark_key_pressed(now);
                    f10_seq_pressed = true;
                    f10_timer       = now;
                    f10_target_ms   = next_f10_hold();
                }
            }
        } else if (TIMER_DIFF_32(now, f10_timer) >= f10_target_ms) {
            if (f10_seq_pressed) {
                uint32_t prev_key = f10_seq_keys[f10_seq_idx];
                unregister_code(prev_key);
                mark_key_pressed(now);
                f10_seq_pressed = false;
                f10_seq_idx++;

                if (f10_seq_idx >= f10_seq_len) {
                    f10_seq_running      = false;
                    f10_timer            = now;
                    f10_target_ms        = next_f10_wait();
                    last_any_press_timer = now;
                    current_key_gap_ms   = rand_quasi_gaussian(F10_POST_GAP_MIN, F10_POST_GAP_MAX);
                } else {
                    bool same_key = (f10_seq_keys[f10_seq_idx] == prev_key);
                    f10_timer     = now;
                    f10_target_ms = next_f10_gap(same_key);
                }
            } else {
                register_code(f10_seq_keys[f10_seq_idx]);
                mark_key_pressed(now);
                f10_seq_pressed = true;
                f10_timer       = now;
                f10_target_ms   = next_f10_hold();
            }
        }
    }
}

static void macro_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    if (macro_needs_tick()) {
        macro_tick();
        update_macro_leds(timer_read32());
        k_work_reschedule(&macro_work, K_MSEC(1));
    } else {
        update_macro_leds(timer_read32());
        k_work_reschedule(&macro_work, K_MSEC(500));
    }
}

static int custom_macro_led_init(const struct device *dev) {
    ARG_UNUSED(dev);
    k_work_reschedule(&macro_work, K_MSEC(500));
    return 0;
}

SYS_INIT(custom_macro_led_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
