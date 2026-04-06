#include "remote.h"
#include "main.h"
#include "nrf24l01.h"
#include "uart.h"
#include "flash.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* �次新增功能��（保持原工� HAL + SysTick + 主循�框架不变）：
 * 1. 要求2：遥控器锁定 / 解锁�10 秒无操作回锁
 * 2. 要求3：OLED 首页、菜单显示�S1/S2 菜单交互
 * 3. 要求4：超时休�
 * 4. 要求5：油� / �� / �仰微�
 * 5. 要求6：摇杆校准（�小� / �� / �大�）
 * 6. 要求7：�控校准触发
 * 7. 要求8：无线重� / 配�
 *
 * 关键函数对应关系�
 * RC_INIT()                 -> �机恢复配�、默认锁�
 * sample_live_channels()    -> 摇杆采样、电池采样�校准映�
 * process_input_events()    -> 锁定/解锁、S1/S2、菜单�航
 * update_remote_output()    -> 根据锁定状�决定实际输出�道
 * Remote_OnTelemetry()      -> 飞控回传数据入口
 * render_home()             -> 首页显示
 * render_menu_root()        -> �级菜�
 * render_menu_sleep()       -> 休眠设置
 * render_menu_trim()        -> �调�置
 * render_menu_stick_cal()   -> 摇杆校准界面
 * render_menu_fc_cal()      -> 飞控校准界面
 * render_menu_rf()          -> 无线重置 / 配�界�
 * enter_standby_if_needed() -> 超时休眠执�
 */

#define REMOTE_CFG_MAGIC         ((uint16_t)0x5A68)
#define REMOTE_UNLOCK_TIMEOUT    ((uint32_t)1000)
#define REMOTE_LONG_PRESS_TICK   ((uint16_t)200)
#define REMOTE_LOCK_LOW_TH       ((uint16_t)1120)
#define REMOTE_LOCK_HIGH_TH      ((uint16_t)1880)
#define REMOTE_NAV_LOW_TH        ((uint16_t)1200)
#define REMOTE_NAV_HIGH_TH       ((uint16_t)1800)
#define REMOTE_NAV_NEUTRAL_LOW   ((uint16_t)1450)
#define REMOTE_NAV_NEUTRAL_HIGH  ((uint16_t)1550)
#define REMOTE_NAV_CONFIRM_TICK  ((uint8_t)3)
#define REMOTE_MENU_ADC_UD_INDEX ((uint8_t)3)
#define REMOTE_MENU_ADC_LR_INDEX ((uint8_t)2)
#define REMOTE_MENU_RAW_LOW_TH   ((uint16_t)1300)
#define REMOTE_MENU_RAW_HIGH_TH  ((uint16_t)2800)
#define REMOTE_MENU_RAW_NL_TH    ((uint16_t)1700)
#define REMOTE_MENU_RAW_NH_TH    ((uint16_t)2400)
#define REMOTE_LEFT_UD_INDEX     ((uint8_t)3)
#define REMOTE_LEFT_LR_INDEX     ((uint8_t)2)
#define REMOTE_RIGHT_UD_INDEX    ((uint8_t)1)
#define REMOTE_RIGHT_LR_INDEX    ((uint8_t)0)
#define REMOTE_MENU_STEP         1
#define REMOTE_SLEEP_STEP        10
#define REMOTE_SLEEP_MAX         600
#define REMOTE_LOCAL_STANDBY_SECONDS 0U
#define REMOTE_STICK_AXIS_COUNT  4
#define REMOTE_ADC_YAW_INDEX     0
#define REMOTE_ADC_THR_INDEX     1
#define REMOTE_ADC_ROL_INDEX     2
#define REMOTE_ADC_PIT_INDEX     3
#define REMOTE_ADC_BAT_INDEX     4
#define REMOTE_BAT_REF_MV        3300U
#define REMOTE_BAT_DIV_NUM       2U
#define REMOTE_BAT_DIV_DEN       1U
/* 按用户最新�求重映射�辑按键�
 * 逻辑 S1 -> 板上 S3 -> PB15 -> KEY3
 * 逻辑 S2 -> 板上 S5 -> PB13 -> KEY5
 * 这样�以释� PA11/PA12，便于后�打�板� USB�
 */
#define REMOTE_S1_PIN            KEY3_Pin
#define REMOTE_S2_PIN            KEY5_Pin

/* [REQ-OLED-CN] 16x16 �� OLED 文�，统一使用 GB2312 字节串，
 * 这样源码保持 UTF-8 也不会因为编辑器编码变化而�致汉字索引失效�
 */
#define ZH_SIGNAL_OK      "\xD0\xC5\xBA\xC5\xBA\xC3"
#define ZH_SIGNAL_LOST    "\xD0\xC5\xBA\xC5\xB6\xCF"
#define ZH_HOLD_MENU      "\xB3\xA4\xB0\xB4S1\xB2\xCB\xB5\xA5"
#define ZH_REMOTE_READY   "\xD2\xA3\xBF\xD8\xBE\xCD\xD0\xF7"
#define ZH_FC_READY       "\xB7\xC9\xBF\xD8\xBE\xCD\xD0\xF7"
#define ZH_HINT_LOCK      "\xD2\xA3\xBF\xD8\xC9\xCF\xCB\xF8"
#define ZH_HINT_UNLOCK    "\xD2\xA3\xBF\xD8\xBD\xE2\xCB\xF8"
#define ZH_HINT_RF_RESET  "\xCE\xDE\xCF\xDF\xD6\xD8\xD6\xC3"
#define ZH_HINT_RF_PAIR   "\xCE\xDE\xCF\xDF\xC5\xE4\xB6\xD4"
#define ZH_HINT_RF_FIRST  "RESET FIRST"
#define ZH_HINT_NO_ACK    "NO ACK"
#define ZH_HINT_SAVE_OK   "\xB1\xA3\xB4\xE6\xB3\xC9\xB9\xA6"
#define ZH_HINT_CAL_OK    "\xD0\xA3\xD7\xBC\xB3\xC9\xB9\xA6"
#define ZH_HINT_FC_CAL    "\xD2\xD1\xB7\xA2\xD0\xA3\xD7\xBC"
#define ZH_HINT_MENU      "\xB2\xCB\xB5\xA5\xB4\xF2\xBF\xAA"
#define ZH_MENU_SLEEP     "\xD0\xDD\xC3\xDF\xC9\xE8\xD6\xC3"
#define ZH_MENU_TRIM      "\xCE\xA2\xB5\xF7\xC9\xE8\xD6\xC3"
#define ZH_MENU_STICK     "\xD2\xA1\xB8\xCB\xD0\xA3\xD7\xBC"
#define ZH_MENU_FC        "\xB7\xC9\xBF\xD8\xD0\xA3\xD7\xBC"
#define ZH_MENU_RF        "\xCE\xDE\xCF\xDF\xC9\xE8\xD6\xC3"
#define ZH_FC_SLEEP       "\xB7\xC9\xBF\xD8\xD0\xDD\xC3\xDF"
#define ZH_TIME_FMT       "\xCA\xB1\xBC\xE4:%3u\xC3\xEB"
#define ZH_NEVER_LOCK     "0=\xD3\xC0\xB2\xBB\xC9\xCF\xCB\xF8"
#define ZH_SAVE_BACK      "S1\xB1\xA3\xB4\xE6S2\xB7\xB5"
#define ZH_CONFIRM_BACK   "S1\xC8\xB7\xC8\xCFS2\xB7\xB5"
#define ZH_TRIM_THR_FMT   "%c\xD3\xCD\xC3\xC5:%5d"
#define ZH_TRIM_ROL_FMT   "%c\xBA\xE1\xB9\xF6:%5d"
#define ZH_TRIM_PIT_FMT   "%c\xB8\xA9\xD1\xF6:%5d"
#define ZH_STICK_PT_FMT   "\xB8\xA9%4u \xD3\xCD%4u"
#define ZH_STICK_RY_FMT   "\xB9\xF6%4u \xBA\xBD%4u"
#define ZH_KEEP_LEVEL     "\xB1\xA3\xB3\xD6\xCB\xAE\xC6\xBD"
#define ZH_SEND_CAL       "S1\xB7\xA2\xCB\xCD\xD0\xA3\xD7\xBC"
#define ZH_BACK           "S2\xB7\xB5\xBB\xD8"
#define ZH_RF_RESET_FMT   "%c1\xD6\xD8\xD6\xC3"
#define ZH_RF_PAIR_FMT    "%c2\xC5\xE4\xB6\xD4"

typedef struct
{
  uint16_t magic;
  int16_t trim_thr;
  int16_t trim_yaw;
  int16_t trim_roll;
  int16_t trim_pitch;
  uint16_t sleep_seconds;
  uint16_t fc_sleep_seconds;
  uint16_t rf_channel;
  uint16_t rf_addr_01;
  uint16_t rf_addr_23;
  uint16_t rf_addr_4;
  uint16_t adc_min[REMOTE_STICK_AXIS_COUNT];
  uint16_t adc_mid[REMOTE_STICK_AXIS_COUNT];
  uint16_t adc_max[REMOTE_STICK_AXIS_COUNT];
} _st_RemoteConfig;

typedef enum
{
  REMOTE_STATE_LOCKED = 0,
  REMOTE_STATE_UNLOCKED,
  REMOTE_STATE_MENU_ROOT,
  REMOTE_STATE_MENU_SLEEP,
  REMOTE_STATE_MENU_TRIM,
  REMOTE_STATE_MENU_STICK_CAL,
  REMOTE_STATE_MENU_FC_CAL,
  REMOTE_STATE_MENU_RF
} remote_state_t;

typedef enum
{
  MENU_ITEM_SLEEP = 0,
  MENU_ITEM_TRIM,
  MENU_ITEM_STICK_CAL,
  MENU_ITEM_FC_CAL,
  MENU_ITEM_RF,
  MENU_ITEM_COUNT
} remote_menu_item_t;

_st_Remote Remote = {1000, 1500, 1500, 1500, 1000, 1000, 1000, 1000, 1000, 1000, 1000};
__IO uint16_t ADC_ConvertedValue[5];
uint32_t SysTick_count = 0;
_st_Offset offset;

static _st_RemoteConfig g_cfg;
static remote_state_t g_state = REMOTE_STATE_LOCKED;
static uint16_t g_live_thr = 1000;
static uint16_t g_live_yaw = 1500;
static uint16_t g_live_roll = 1500;
static uint16_t g_live_pitch = 1500;
static uint16_t g_tx_battery_mv = 0;
static uint16_t g_fc_battery_mv = 0;
static uint8_t g_menu_index = 0;
static uint8_t g_sleep_index = 0;
static uint8_t g_trim_index = 0;
static uint8_t g_rf_index = 0;
static uint8_t g_fc_cal_ticks = 0;
static uint16_t g_cal_min[REMOTE_STICK_AXIS_COUNT];
static uint16_t g_cal_max[REMOTE_STICK_AXIS_COUNT];
static uint32_t g_last_input_tick = 0;
static uint32_t g_last_telemetry_tick = 0;
static uint32_t g_hint_until_tick = 0;
static char g_hint_line[17] = "";
static uint8_t g_oled_cache_valid = 0;
static uint8_t g_oled_line_cache[4][17];
static uint8_t g_home_icon_cache = 0xFFU;
static uint16_t g_home_display_mv_cache = 0xFFFFU;
static uint8_t g_home_rf_cache = 0xFFU;
static uint16_t g_home_channel_cache = 0xFFFFU;
static uint8_t g_pending_runtime_cmd_active = 0U;
static uint8_t g_pending_runtime_cmd_len = 0U;
static uint8_t g_pending_runtime_cmd_frame[16] = {0};
static uint8_t g_pending_runtime_cmd_retries = 0U;
static uint8_t g_pending_runtime_cmd_function = 0U;
static uint8_t g_pending_runtime_cmd_checksum = 0U;
static uint8_t g_pending_runtime_apply_rf = 0U;
static uint16_t g_pending_rf_channel = 0U;
static uint16_t g_pending_rf_addr_01 = 0x2211U;
static uint16_t g_pending_rf_addr_23 = 0x4433U;
static uint16_t g_pending_rf_addr_4 = 0x0055U;
static const char *g_pending_runtime_hint = 0;
static uint8_t g_pending_runtime_kind = 0U;
static uint8_t g_rf_pair_ready = 0U;

static void load_default_config(void);
static void load_config_from_flash(void);
static void save_config_to_flash(void);
static void apply_config(void);
static void queue_runtime_command(uint8_t function, const uint8_t *payload, uint8_t payload_len, uint8_t retries);
static void queue_rf_runtime_update(uint16_t channel, uint16_t addr_01, uint16_t addr_23, uint16_t addr_4, const char *hint, uint8_t runtime_kind);
static void queue_fc_sleep_runtime_update(void);
static void service_pending_runtime_command(void);
static void center_trim_calibration(void);
static uint16_t map_linear_channel(uint16_t raw, uint16_t min_value, uint16_t max_value, uint8_t invert);
static uint16_t map_center_channel(uint16_t raw, uint16_t min_value, uint16_t mid_value, uint16_t max_value, uint8_t invert);
static uint16_t adc_to_battery_mv(uint16_t raw);
static void init_stick_calibration_capture(void);
static void update_stick_calibration_capture(void);
static void save_stick_calibration_capture(void);
static void sample_live_channels(void);
static void update_remote_output(void);
static void process_input_events(void);
static void set_remote_locked(uint8_t locked);
static void enter_menu(void);
static void exit_menu(void);
static void handle_nav_up(void);
static void handle_nav_down(void);
static void handle_nav_left(void);
static void handle_nav_right(void);
static void handle_s1_short(void);
static void handle_s2_short(void);
static void draw_ascii_line(uint8_t row, const char *text);
static void draw_menu_line(uint8_t row, const char *text);
static void draw_lock_status_icon(uint8_t locked);
static void clear_status_icon_area(void);
static void draw_home_channel_badge(void);
static void draw_home_top_line(const char *text);
static void show_voltage(uint8_t x, uint8_t row, uint16_t mv);
static void render_hint_line(void);
static void set_hint(const char *text, uint16_t duration_tick);
static void render_home(void);
static void render_menu_root(void);
static void render_menu_sleep(void);
static void render_menu_trim(void);
static void render_menu_stick_cal(void);
static void render_menu_fc_cal(void);
static void render_menu_rf(void);
static void randomize_rf_pair(void);
static void apply_rf_defaults(void);
static void enter_standby_if_needed(void);
static void set_safe_channels(void);
static uint8_t button_is_pressed_port(GPIO_TypeDef *port, uint16_t pin);
static void invalidate_oled_cache(void);
void NRF_SEND(void);

static void load_default_config(void)
{
  uint8_t i;

  g_cfg.magic = REMOTE_CFG_MAGIC;
  g_cfg.trim_thr = 0;
  g_cfg.trim_yaw = 0;
  g_cfg.trim_roll = 0;
  g_cfg.trim_pitch = 0;
  /* [REQ-4][SLEEP-SEMANTIC] 菜单里的休眠时长改为“�控无操作休眠时间��
   * 遥控器本机待机不再由菜单控制，默认关�，避免�义混淆�
   */
  g_cfg.sleep_seconds = REMOTE_LOCAL_STANDBY_SECONDS;
  g_cfg.fc_sleep_seconds = 60;
  g_cfg.rf_channel = 0;
  g_cfg.rf_addr_01 = 0x2211;
  g_cfg.rf_addr_23 = 0x4433;
  g_cfg.rf_addr_4 = 0x0055;
  for (i = 0; i < REMOTE_STICK_AXIS_COUNT; i++)
  {
    g_cfg.adc_min[i] = 0;
    g_cfg.adc_mid[i] = 2048;
    g_cfg.adc_max[i] = 4095;
  }
}

static void load_config_from_flash(void)
{
  const _st_RemoteConfig *flash_cfg = (const _st_RemoteConfig *)FLASH_Start_Addr;

  if (flash_cfg->magic != REMOTE_CFG_MAGIC)
  {
    load_default_config();
    center_trim_calibration();
    g_cfg.trim_thr = offset.thr;
    g_cfg.trim_yaw = offset.yaw;
    g_cfg.trim_roll = offset.roll;
    g_cfg.trim_pitch = offset.pitch;
    save_config_to_flash();
    return;
  }

  memcpy(&g_cfg, flash_cfg, sizeof(g_cfg));

  if ((g_cfg.fc_sleep_seconds > REMOTE_SLEEP_MAX) ||
      (g_cfg.adc_mid[0] > 4095U) || (g_cfg.adc_mid[1] > 4095U) ||
      (g_cfg.adc_mid[2] > 4095U) || (g_cfg.adc_mid[3] > 4095U))
  {
    int16_t keep_thr = g_cfg.trim_thr;
    int16_t keep_yaw = g_cfg.trim_yaw;
    int16_t keep_roll = g_cfg.trim_roll;
    int16_t keep_pitch = g_cfg.trim_pitch;
    uint16_t keep_channel = g_cfg.rf_channel;
    uint16_t keep_addr_01 = g_cfg.rf_addr_01;
    uint16_t keep_addr_23 = g_cfg.rf_addr_23;
    uint16_t keep_addr_4 = g_cfg.rf_addr_4;

    load_default_config();
    g_cfg.sleep_seconds = REMOTE_LOCAL_STANDBY_SECONDS;
    g_cfg.trim_thr = keep_thr;
    g_cfg.trim_yaw = keep_yaw;
    g_cfg.trim_roll = keep_roll;
    g_cfg.trim_pitch = keep_pitch;
    g_cfg.rf_channel = keep_channel;
    g_cfg.rf_addr_01 = keep_addr_01;
    g_cfg.rf_addr_23 = keep_addr_23;
    g_cfg.rf_addr_4 = keep_addr_4;
  }
}

static void save_config_to_flash(void)
{
  g_cfg.magic = REMOTE_CFG_MAGIC;
  writedata_to_flash((int16_t *)&g_cfg, sizeof(g_cfg) / 2U, FLASH_Start_Addr);
}

static void queue_runtime_command(uint8_t function, const uint8_t *payload, uint8_t payload_len, uint8_t retries)
{
  uint8_t i;
  uint8_t checksum = 0U;

  if (payload_len > 10U)
  {
    payload_len = 10U;
  }

  g_pending_runtime_cmd_frame[0] = 0xAAU;
  g_pending_runtime_cmd_frame[1] = 0xAFU;
  g_pending_runtime_cmd_frame[2] = function;
  g_pending_runtime_cmd_frame[3] = payload_len;
  for (i = 0U; i < payload_len; i++)
  {
    g_pending_runtime_cmd_frame[4U + i] = payload[i];
  }
  for (i = 0U; i < (uint8_t)(payload_len + 4U); i++)
  {
    checksum = (uint8_t)(checksum + g_pending_runtime_cmd_frame[i]);
  }
  g_pending_runtime_cmd_frame[4U + payload_len] = checksum;
  g_pending_runtime_cmd_len = (uint8_t)(payload_len + 5U);
  g_pending_runtime_cmd_function = function;
  g_pending_runtime_cmd_checksum = checksum;
  g_pending_runtime_cmd_retries = (retries == 0U) ? 1U : retries;
  g_pending_runtime_cmd_active = 1U;
}

static void queue_rf_runtime_update(uint16_t channel, uint16_t addr_01, uint16_t addr_23, uint16_t addr_4, const char *hint, uint8_t runtime_kind)
{
  uint8_t payload[6];

  payload[0] = (uint8_t)channel;
  payload[1] = (uint8_t)(addr_01 & 0xFFU);
  payload[2] = (uint8_t)(addr_01 >> 8);
  payload[3] = (uint8_t)(addr_23 & 0xFFU);
  payload[4] = (uint8_t)(addr_23 >> 8);
  payload[5] = (uint8_t)(addr_4 & 0xFFU);

  g_pending_rf_channel = channel;
  g_pending_rf_addr_01 = addr_01;
  g_pending_rf_addr_23 = addr_23;
  g_pending_rf_addr_4 = addr_4;
  g_pending_runtime_apply_rf = 1U;
  g_pending_runtime_hint = hint;
  g_pending_runtime_kind = runtime_kind;
  queue_runtime_command(0x04U, payload, sizeof(payload), 20U);
}

static void queue_fc_sleep_runtime_update(void)
{
  g_pending_runtime_apply_rf = 0U;
  g_pending_runtime_hint = ZH_HINT_SAVE_OK;
  g_pending_runtime_kind = 0U;
}

static void service_pending_runtime_command(void)
{
  if ((g_pending_runtime_cmd_active == 0U) || (g_pending_runtime_cmd_len == 0U))
  {
    return;
  }

  NRF24L01_TxPacket(g_pending_runtime_cmd_frame, g_pending_runtime_cmd_len);

  if (g_pending_runtime_cmd_retries > 0U)
  {
    g_pending_runtime_cmd_retries--;
  }

  if (g_pending_runtime_cmd_retries == 0U)
  {
    uint8_t failed_kind = g_pending_runtime_kind;
    g_pending_runtime_cmd_active = 0U;
    g_pending_runtime_cmd_function = 0U;
    g_pending_runtime_cmd_checksum = 0U;
    g_pending_runtime_apply_rf = 0U;
    g_pending_runtime_kind = 0U;
    g_pending_runtime_hint = 0;
    if ((failed_kind == 1U) || (failed_kind == 2U) || (failed_kind == 3U))
    {
      set_hint(ZH_HINT_NO_ACK, 150);
    }
  }
}

static void apply_config(void)
{
  uint8_t rf_addr[5];

  offset.flag = 0x0066;
  offset.thr = g_cfg.trim_thr;
  offset.yaw = g_cfg.trim_yaw;
  offset.roll = g_cfg.trim_roll;
  offset.pitch = g_cfg.trim_pitch;

  rf_addr[0] = (uint8_t)(g_cfg.rf_addr_01 & 0xFF);
  rf_addr[1] = (uint8_t)(g_cfg.rf_addr_01 >> 8);
  rf_addr[2] = (uint8_t)(g_cfg.rf_addr_23 & 0xFF);
  rf_addr[3] = (uint8_t)(g_cfg.rf_addr_23 >> 8);
  rf_addr[4] = (uint8_t)(g_cfg.rf_addr_4 & 0xFF);
  NRF24L01_SetChannelAddress((uint8_t)g_cfg.rf_channel, rf_addr);
}

static void center_trim_calibration(void)
{
  uint8_t i;
  int32_t sum_thr = 0;
  int32_t sum_yaw = 0;
  int32_t sum_roll = 0;
  int32_t sum_pitch = 0;

  HAL_Delay(1000);
  for (i = 0; i < 20; i++)
  {
    sum_thr += ADC_ConvertedValue[REMOTE_ADC_THR_INDEX];
    sum_yaw += ADC_ConvertedValue[REMOTE_ADC_YAW_INDEX] - 2000;
    sum_roll += ADC_ConvertedValue[REMOTE_ADC_ROL_INDEX] - 2000;
    sum_pitch += ADC_ConvertedValue[REMOTE_ADC_PIT_INDEX] - 2000;
    HAL_Delay(50);
  }

  offset.thr = (int16_t)(-(sum_thr + 40) / 80);
  offset.yaw = (int16_t)((sum_yaw + 40) / 80);
  offset.roll = (int16_t)((sum_roll + 40) / 80);
  offset.pitch = (int16_t)(-(sum_pitch + 40) / 80);

  g_cfg.adc_mid[REMOTE_ADC_YAW_INDEX] = ADC_ConvertedValue[REMOTE_ADC_YAW_INDEX];
  g_cfg.adc_mid[REMOTE_ADC_THR_INDEX] = ADC_ConvertedValue[REMOTE_ADC_THR_INDEX];
  g_cfg.adc_mid[REMOTE_ADC_ROL_INDEX] = ADC_ConvertedValue[REMOTE_ADC_ROL_INDEX];
  g_cfg.adc_mid[REMOTE_ADC_PIT_INDEX] = ADC_ConvertedValue[REMOTE_ADC_PIT_INDEX];
}

void RC_INIT(void)
{
  /* �文�明�
   * �机初始化入口�
   * 在这里恢� Flash �保存的菜单参数�微调参数�校准参数和无线参数�
   * g_state 的默认�保持为锁定，因此开机后不会直接输出危险通道量�
   */
  load_config_from_flash();
  apply_config();
  g_last_input_tick = SysTick_count;
}

static uint16_t map_linear_channel(uint16_t raw, uint16_t min_value, uint16_t max_value, uint8_t invert)
{
  uint32_t value;

  if (max_value <= min_value)
  {
    value = 1500U;
  }
  else if (raw <= min_value)
  {
    value = 1000U;
  }
  else if (raw >= max_value)
  {
    value = 2000U;
  }
  else
  {
    value = 1000U + ((uint32_t)(raw - min_value) * 1000U) / (uint32_t)(max_value - min_value);
  }

  if (invert != 0U)
  {
    value = 3000U - value;
  }
  return (uint16_t)value;
}

static uint16_t map_center_channel(uint16_t raw, uint16_t min_value, uint16_t mid_value, uint16_t max_value, uint8_t invert)
{
  uint32_t value;

  if ((mid_value <= min_value) || (max_value <= mid_value))
  {
    value = 1500U;
  }
  else if (raw <= mid_value)
  {
    if (raw <= min_value)
    {
      value = 1000U;
    }
    else
    {
      value = 1000U + ((uint32_t)(raw - min_value) * 500U) / (uint32_t)(mid_value - min_value);
    }
  }
  else
  {
    if (raw >= max_value)
    {
      value = 2000U;
    }
    else
    {
      value = 1500U + ((uint32_t)(raw - mid_value) * 500U) / (uint32_t)(max_value - mid_value);
    }
  }

  if (invert != 0U)
  {
    value = 3000U - value;
  }
  return (uint16_t)value;
}

static uint16_t adc_to_battery_mv(uint16_t raw)
{
  uint32_t mv = (uint32_t)raw * REMOTE_BAT_REF_MV * REMOTE_BAT_DIV_NUM;

  mv /= (4095U * REMOTE_BAT_DIV_DEN);
  return (uint16_t)mv;
}

static void init_stick_calibration_capture(void)
{
  uint8_t i;

  for (i = 0; i < REMOTE_STICK_AXIS_COUNT; i++)
  {
    g_cal_min[i] = ADC_ConvertedValue[i];
    g_cal_max[i] = ADC_ConvertedValue[i];
  }
}

static void update_stick_calibration_capture(void)
{
  uint8_t i;

  for (i = 0; i < REMOTE_STICK_AXIS_COUNT; i++)
  {
    if (ADC_ConvertedValue[i] < g_cal_min[i])
    {
      g_cal_min[i] = ADC_ConvertedValue[i];
    }
    if (ADC_ConvertedValue[i] > g_cal_max[i])
    {
      g_cal_max[i] = ADC_ConvertedValue[i];
    }
  }
}

static void save_stick_calibration_capture(void)
{
  uint8_t i;

  for (i = 0; i < REMOTE_STICK_AXIS_COUNT; i++)
  {
    if ((g_cal_max[i] > g_cal_min[i]) && ((g_cal_max[i] - g_cal_min[i]) > 500U))
    {
      g_cfg.adc_min[i] = g_cal_min[i];
      g_cfg.adc_max[i] = g_cal_max[i];
    }
    g_cfg.adc_mid[i] = ADC_ConvertedValue[i];
  }
}

static void sample_live_channels(void)
{
  static uint16_t last_thr = 1000;
  static uint16_t last_yaw = 1500;
  static uint16_t last_roll = 1500;
  static uint16_t last_pitch = 1500;
  uint16_t thr;
  uint16_t yaw;
  uint16_t roll;
  uint16_t pitch;

  /* �文�明�
   * 这里统一完成“ADC 原�� -> 遥控�(1000~2000)”的变换�
   * 主�包��
   * 1. 按最小�/��/�大�做校准映射
   * 2. 叠加�调量
   * 3. 做简单低通滤�，减小抖�
   * 4. 顺手采集�机电池电�
   */
  thr = (uint16_t)(map_linear_channel(
      ADC_ConvertedValue[REMOTE_ADC_THR_INDEX],
      g_cfg.adc_min[REMOTE_ADC_THR_INDEX],
      g_cfg.adc_max[REMOTE_ADC_THR_INDEX],
      0U) + offset.thr);
  yaw = (uint16_t)(map_center_channel(
      ADC_ConvertedValue[REMOTE_ADC_YAW_INDEX],
      g_cfg.adc_min[REMOTE_ADC_YAW_INDEX],
      g_cfg.adc_mid[REMOTE_ADC_YAW_INDEX],
      g_cfg.adc_max[REMOTE_ADC_YAW_INDEX],
      1U) + offset.yaw);
  roll = (uint16_t)(map_center_channel(
      ADC_ConvertedValue[REMOTE_ADC_ROL_INDEX],
      g_cfg.adc_min[REMOTE_ADC_ROL_INDEX],
      g_cfg.adc_mid[REMOTE_ADC_ROL_INDEX],
      g_cfg.adc_max[REMOTE_ADC_ROL_INDEX],
      1U) + offset.roll);
  pitch = (uint16_t)(map_center_channel(
      ADC_ConvertedValue[REMOTE_ADC_PIT_INDEX],
      g_cfg.adc_min[REMOTE_ADC_PIT_INDEX],
      g_cfg.adc_mid[REMOTE_ADC_PIT_INDEX],
      g_cfg.adc_max[REMOTE_ADC_PIT_INDEX],
      0U) + offset.pitch);

  if (thr < 1000U) thr = 1000U;
  if (thr > 2000U) thr = 2000U;
  if (yaw < 1000U) yaw = 1000U;
  if (yaw > 2000U) yaw = 2000U;
  if (roll < 1000U) roll = 1000U;
  if (roll > 2000U) roll = 2000U;
  if (pitch < 1000U) pitch = 1000U;
  if (pitch > 2000U) pitch = 2000U;

  g_live_thr = (uint16_t)((thr + 3U * last_thr + 2U) >> 2);
  g_live_yaw = (uint16_t)((yaw + 3U * last_yaw + 2U) >> 2);
  g_live_roll = (uint16_t)((roll + 3U * last_roll + 2U) >> 2);
  g_live_pitch = (uint16_t)((pitch + 3U * last_pitch + 2U) >> 2);

  last_thr = g_live_thr;
  last_yaw = g_live_yaw;
  last_roll = g_live_roll;
  last_pitch = g_live_pitch;

  /* �文�明�
   * �机电池电压来� BAT_DET 通道�
   * 这里也做低�滤�，避免�页顶�因为电压微小变化�繁�烁�
   */
  {
    uint16_t bat_mv = adc_to_battery_mv(ADC_ConvertedValue[REMOTE_ADC_BAT_INDEX]);
    if (g_tx_battery_mv == 0U)
    {
      g_tx_battery_mv = bat_mv;
    }
    else
    {
      g_tx_battery_mv = (uint16_t)((3U * g_tx_battery_mv + bat_mv + 2U) >> 2);
    }
  }

  if (g_state == REMOTE_STATE_MENU_STICK_CAL)
  {
    update_stick_calibration_capture();
  }
}

static void set_safe_channels(void)
{
  Remote.thr = 1000;
  Remote.yaw = 1500;
  Remote.roll = 1500;
  Remote.pitch = 1500;
}

static void update_remote_output(void)
{
  /* �文�明�
   * 解锁时输出实时摇杆量�
   * 锁定时输出安全�道值�
   * 这样无需改动原来� NRF 发包结构，就能实现�锁定不出控制量”�
   */
  if (g_state == REMOTE_STATE_UNLOCKED)
  {
    Remote.thr = g_live_thr;
    Remote.yaw = g_live_yaw;
    Remote.roll = g_live_roll;
    Remote.pitch = g_live_pitch;
  }
  else
  {
    set_safe_channels();
  }

  /* �文�明�
   * 飞控校准复用 AUX7 作为�次�触发量�
   * 用户�认校准后，AUX7 会��时间拉高，供飞控识别�
   */
  if (g_fc_cal_ticks > 0U)
  {
    Remote.AUX7 = 2000;
    g_fc_cal_ticks--;
  }
  else
  {
    Remote.AUX7 = 1000;
  }
}

static void set_remote_locked(uint8_t locked)
{
  /* �文�明�
   * �有锁�/解锁状�切换统�从这里走�
   * 便于同时处理安全输出、提示信�、�时器�位�
   */
  if (locked != 0U)
  {
    g_state = REMOTE_STATE_LOCKED;
    set_safe_channels();
    set_hint(ZH_HINT_LOCK, 120);
  }
  else
  {
    g_state = REMOTE_STATE_UNLOCKED;
    g_last_input_tick = SysTick_count;
    set_hint(ZH_HINT_UNLOCK, 120);
  }
}

static void enter_menu(void)
{
  /* �文�明�
   * 锁定状�下长按 S1 2 秒进入菜单�
   * 进入菜单时顺便把各级菜单光标复位，防止残留上次位��
   */
  g_state = REMOTE_STATE_MENU_ROOT;
  g_menu_index = 0;
  g_sleep_index = 0;
  g_trim_index = 0;
  g_rf_index = 0;
}

static void exit_menu(void)
{
  g_state = REMOTE_STATE_LOCKED;
}

static uint8_t button_is_pressed_port(GPIO_TypeDef *port, uint16_t pin)
{
  return (uint8_t)((port->IDR & pin) == 0U);
}

static void invalidate_oled_cache(void)
{
  uint8_t i;
  uint8_t j;

  g_oled_cache_valid = 0;
  g_home_icon_cache = 0xFFU;
  g_home_display_mv_cache = 0xFFFFU;
  g_home_rf_cache = 0xFFU;
  g_home_channel_cache = 0xFFFFU;
  for (i = 0; i < 4U; i++)
  {
    for (j = 0; j < 17U; j++)
    {
      g_oled_line_cache[i][j] = 0U;
    }
  }
}

static void handle_nav_up(void)
{
  /* [REQ-3] Left stick up/down selects different menu entries. */
  if (g_state == REMOTE_STATE_MENU_ROOT)
  {
    if (g_menu_index > 0U)
    {
      g_menu_index--;
    }
  }
  else if (g_state == REMOTE_STATE_MENU_SLEEP)
  {
    if (g_sleep_index > 0U)
    {
      g_sleep_index--;
    }
  }
  else if (g_state == REMOTE_STATE_MENU_TRIM)
  {
    if (g_trim_index > 0U)
    {
      g_trim_index--;
    }
  }
  else if (g_state == REMOTE_STATE_MENU_RF)
  {
    g_rf_index = 0;
  }
}

static void handle_nav_down(void)
{
  if (g_state == REMOTE_STATE_MENU_ROOT)
  {
    if (g_menu_index + 1U < MENU_ITEM_COUNT)
    {
      g_menu_index++;
    }
  }
  else if (g_state == REMOTE_STATE_MENU_SLEEP)
  {
    g_sleep_index = 0U;
  }
  else if (g_state == REMOTE_STATE_MENU_TRIM)
  {
    if (g_trim_index < 2U)
    {
      g_trim_index++;
    }
  }
  else if (g_state == REMOTE_STATE_MENU_RF)
  {
    g_rf_index = 1;
  }
}

static void handle_nav_left(void)
{
  /* [REQ-3][REQ-4][REQ-5] Left stick left/right adjusts parameter values. */
  if (g_state == REMOTE_STATE_MENU_SLEEP)
  {
    uint16_t *target = &g_cfg.fc_sleep_seconds;

    if (*target >= REMOTE_SLEEP_STEP)
    {
      *target = (uint16_t)(*target - REMOTE_SLEEP_STEP);
    }
  }
  else if (g_state == REMOTE_STATE_MENU_TRIM)
  {
    if (g_trim_index == 0U)
    {
      g_cfg.trim_thr -= REMOTE_MENU_STEP;
    }
    else if (g_trim_index == 1U)
    {
      g_cfg.trim_roll -= REMOTE_MENU_STEP;
    }
    else
    {
      g_cfg.trim_pitch -= REMOTE_MENU_STEP;
    }
    apply_config();
  }
}

static void handle_nav_right(void)
{
  if (g_state == REMOTE_STATE_MENU_SLEEP)
  {
    uint16_t *target = &g_cfg.fc_sleep_seconds;

    if ((*target + REMOTE_SLEEP_STEP) <= REMOTE_SLEEP_MAX)
    {
      *target = (uint16_t)(*target + REMOTE_SLEEP_STEP);
    }
  }
  else if (g_state == REMOTE_STATE_MENU_TRIM)
  {
    if (g_trim_index == 0U)
    {
      g_cfg.trim_thr += REMOTE_MENU_STEP;
    }
    else if (g_trim_index == 1U)
    {
      g_cfg.trim_roll += REMOTE_MENU_STEP;
    }
    else
    {
      g_cfg.trim_pitch += REMOTE_MENU_STEP;
    }
    apply_config();
  }
}

static void apply_rf_defaults(void)
{
  /* [REQ-8 reset] Send defaults on the current RF link first, then switch local RF. */
  queue_rf_runtime_update(0U, 0x2211U, 0x4433U, 0x0055U, ZH_HINT_RF_RESET, 1U);
}

static void randomize_rf_pair(void)
{
  /* [REQ-8 pair] Generate a random RF channel/address, notify FC first, then switch local RF. */
  uint32_t seed = SysTick_count + ADC_ConvertedValue[0] + (ADC_ConvertedValue[1] << 3) +
                  (ADC_ConvertedValue[2] << 7) + (ADC_ConvertedValue[3] << 11);
  uint8_t addr[5];
  uint8_t i;
  uint16_t channel;
  uint16_t addr_01;
  uint16_t addr_23;
  uint16_t addr_4;

  srand(seed);
  channel = (uint16_t)((rand() % 125) + 1);
  for (i = 0; i < 5; i++)
  {
    addr[i] = (uint8_t)((rand() % 0xFE) + 1);
  }

  addr_01 = (uint16_t)(addr[0] | ((uint16_t)addr[1] << 8));
  addr_23 = (uint16_t)(addr[2] | ((uint16_t)addr[3] << 8));
  addr_4 = addr[4];
  queue_rf_runtime_update(channel, addr_01, addr_23, addr_4, ZH_HINT_RF_PAIR, 2U);
}

static void handle_s1_short(void)
{
  /* �文�明�
   * S1 �按统�表示“确� / 进入下一� / 执�当前功能��
   * 不同菜单页的�认动作都集中在这里�理�
   */
  if (g_state == REMOTE_STATE_MENU_ROOT)
  {
    switch (g_menu_index)
    {
      case MENU_ITEM_SLEEP:
        g_state = REMOTE_STATE_MENU_SLEEP;
        g_sleep_index = 0;
        break;
      case MENU_ITEM_TRIM:
        g_state = REMOTE_STATE_MENU_TRIM;
        g_trim_index = 0;
        break;
      case MENU_ITEM_STICK_CAL:
        g_state = REMOTE_STATE_MENU_STICK_CAL;
        init_stick_calibration_capture();
        break;
      case MENU_ITEM_FC_CAL:
        g_state = REMOTE_STATE_MENU_FC_CAL;
        break;
      case MENU_ITEM_RF:
        g_state = REMOTE_STATE_MENU_RF;
        g_rf_index = 0;
        break;
      default:
        break;
    }
  }
  else if ((g_state == REMOTE_STATE_MENU_SLEEP) || (g_state == REMOTE_STATE_MENU_TRIM))
  {
    save_config_to_flash();
    if (g_state == REMOTE_STATE_MENU_SLEEP)
    {
      queue_fc_sleep_runtime_update();
    }
    else
    {
      apply_config();
      set_hint(ZH_HINT_SAVE_OK, 120);
    }
    g_state = REMOTE_STATE_MENU_ROOT;
  }
  else if (g_state == REMOTE_STATE_MENU_STICK_CAL)
  {
    /* [REQ-6] Save full min/max stick calibration after one full stick rotation. */
    save_stick_calibration_capture();
    center_trim_calibration();
    g_cfg.trim_thr = offset.thr;
    g_cfg.trim_yaw = offset.yaw;
    g_cfg.trim_roll = offset.roll;
    g_cfg.trim_pitch = offset.pitch;
    save_config_to_flash();
    apply_config();
    g_state = REMOTE_STATE_MENU_ROOT;
    set_hint(ZH_HINT_CAL_OK, 150);
  }
  else if (g_state == REMOTE_STATE_MENU_FC_CAL)
  {
    /* [REQ-7] Send a short calibration trigger window to the flight controller. */
    g_fc_cal_ticks = 100;
    g_state = REMOTE_STATE_MENU_ROOT;
    set_hint(ZH_HINT_FC_CAL, 150);
  }
  else if (g_state == REMOTE_STATE_MENU_RF)
  {
    if (g_rf_index == 0U)
    {
      apply_rf_defaults();
      g_state = REMOTE_STATE_MENU_ROOT;
    }
    else
    {
      if (g_rf_pair_ready == 0U)
      {
        set_hint(ZH_HINT_RF_FIRST, 150);
      }
      else
      {
        randomize_rf_pair();
        g_state = REMOTE_STATE_MENU_ROOT;
      }
    }
  }
}

static void handle_s2_short(void)
{
  /* �文�明�
   * S2 �按统�表示“取� / 返回上一级��
   * �级菜单返回锁定页，二级菜单返回一级菜单�
   */
  if (g_state == REMOTE_STATE_MENU_ROOT)
  {
    exit_menu();
  }
  else if ((g_state != REMOTE_STATE_LOCKED) && (g_state != REMOTE_STATE_UNLOCKED))
  {
    g_state = REMOTE_STATE_MENU_ROOT;
  }
}

static void process_input_events(void)
{
  /* �文�明�
   * �函数�整�人机交互状态机的核心，负责�
   * 1. 锁定/解锁手势识别
   * 2. S1 长按进菜�
   * 3. S1/S2 ��
   * 4. 摇杆菜单导航
   * 5. 10 秒无操作�动回�
   */
  static uint8_t s1_prev = 0;
  static uint8_t s2_prev = 0;
  static uint8_t s1_stable = 0;
  static uint8_t s2_stable = 0;
  static uint8_t s1_debounce = 0;
  static uint8_t s2_debounce = 0;
  static uint16_t s1_hold = 0;
  static uint8_t up_armed = 1;
  static uint8_t down_armed = 1;
  static uint8_t left_armed = 1;
  static uint8_t right_armed = 1;
  static uint8_t up_count = 0;
  static uint8_t down_count = 0;
  static uint8_t left_count = 0;
  static uint8_t right_count = 0;
  static uint16_t prev_thr = 1000;
  static uint16_t prev_yaw = 1500;
  static uint16_t prev_roll = 1500;
  static uint16_t prev_pitch = 1500;
  uint16_t menu_ud_raw = ADC_ConvertedValue[REMOTE_MENU_ADC_UD_INDEX];
  uint16_t menu_lr_raw = ADC_ConvertedValue[REMOTE_MENU_ADC_LR_INDEX];
  uint16_t left_ud_raw = ADC_ConvertedValue[REMOTE_LEFT_UD_INDEX];
  uint16_t left_lr_raw = ADC_ConvertedValue[REMOTE_LEFT_LR_INDEX];
  uint16_t right_ud_raw = ADC_ConvertedValue[REMOTE_RIGHT_UD_INDEX];
  uint16_t right_lr_raw = ADC_ConvertedValue[REMOTE_RIGHT_LR_INDEX];
  uint8_t s1_raw = button_is_pressed_port(KEY3_GPIO_Port, REMOTE_S1_PIN);
  uint8_t s2_raw = button_is_pressed_port(KEY5_GPIO_Port, REMOTE_S2_PIN);
  uint8_t s1_now;
  uint8_t s2_now;
  uint8_t nav_up = (uint8_t)(menu_ud_raw > REMOTE_MENU_RAW_HIGH_TH);
  uint8_t nav_down = (uint8_t)(menu_ud_raw < REMOTE_MENU_RAW_LOW_TH);
  uint8_t nav_left = (uint8_t)(menu_lr_raw < REMOTE_MENU_RAW_LOW_TH);
  uint8_t nav_right = (uint8_t)(menu_lr_raw > REMOTE_MENU_RAW_HIGH_TH);
  uint8_t unlock_combo = (uint8_t)((left_ud_raw < REMOTE_MENU_RAW_LOW_TH) &&
                                   (left_lr_raw < REMOTE_MENU_RAW_LOW_TH) &&
                                   (right_ud_raw < REMOTE_MENU_RAW_LOW_TH) &&
                                   (right_lr_raw > REMOTE_MENU_RAW_HIGH_TH));
  uint8_t relock_combo = (uint8_t)((left_ud_raw < REMOTE_MENU_RAW_LOW_TH) &&
                                   (left_lr_raw > REMOTE_MENU_RAW_HIGH_TH) &&
                                   (right_ud_raw < REMOTE_MENU_RAW_LOW_TH) &&
                                   (right_lr_raw < REMOTE_MENU_RAW_LOW_TH));
  uint8_t allow_nav = (uint8_t)((g_state != REMOTE_STATE_LOCKED) && (g_state != REMOTE_STATE_UNLOCKED));

  if (s1_raw == s1_stable)
  {
    s1_debounce = 0U;
  }
  else
  {
    if (s1_debounce < 2U)
    {
      s1_debounce++;
    }
    if (s1_debounce >= 2U)
    {
      s1_stable = s1_raw;
      s1_debounce = 0U;
    }
  }

  if (s2_raw == s2_stable)
  {
    s2_debounce = 0U;
  }
  else
  {
    if (s2_debounce < 2U)
    {
      s2_debounce++;
    }
    if (s2_debounce >= 2U)
    {
      s2_stable = s2_raw;
      s2_debounce = 0U;
    }
  }

  s1_now = s1_stable;
  s2_now = s2_stable;

  if ((abs((int)g_live_thr - (int)prev_thr) > 8) ||
      (abs((int)g_live_yaw - (int)prev_yaw) > 8) ||
      (abs((int)g_live_roll - (int)prev_roll) > 8) ||
      (abs((int)g_live_pitch - (int)prev_pitch) > 8) ||
      (s1_now != 0U) || (s2_now != 0U))
  {
    g_last_input_tick = SysTick_count;
  }

  prev_thr = g_live_thr;
  prev_yaw = g_live_yaw;
  prev_roll = g_live_roll;
  prev_pitch = g_live_pitch;

  /* �文�明�
   * 锁定/解锁直接使用摇杆原� ADC 四�判��
   * 不依赖后�的�道映射，避免左右摇杆映射调整后手势失效�
   */
  if ((g_state == REMOTE_STATE_LOCKED) && (unlock_combo != 0U))
  {
    set_remote_locked(0);
  }
  else if ((g_state == REMOTE_STATE_UNLOCKED) && (relock_combo != 0U))
  {
    set_remote_locked(1);
  }

  if ((g_state == REMOTE_STATE_UNLOCKED) &&
      ((SysTick_count - g_last_input_tick) >= REMOTE_UNLOCK_TIMEOUT))
  {
    set_remote_locked(1);
  }

  if (s1_now != 0U)
  {
    if (s1_hold < 0xFFFFU)
    {
      s1_hold++;
    }
    if ((g_state == REMOTE_STATE_LOCKED) && (s1_hold == REMOTE_LONG_PRESS_TICK))
    {
      enter_menu();
      set_hint(ZH_HINT_MENU, 120);
    }

    if ((s1_prev == 0U) &&
        (g_state != REMOTE_STATE_LOCKED) &&
        (g_state != REMOTE_STATE_UNLOCKED))
    {
      /* �文�明�
       * 菜单�� S1 采用“按下确认�，
       * 不再依赖松手�间，更�合当前板子的按��描节拍�
       */
      handle_s1_short();
    }
  }
  else
  {
    s1_hold = 0;
  }

  /* �文�明�
   * S2 采用“按下返回��
   * 当前按用户�求固定映射到板� S5(PB13)�
   */
  if ((s2_prev == 0U) && (s2_now != 0U))
  {
    handle_s2_short();
  }

  if (allow_nav != 0U)
  {
    /* �文�明�
     * 菜单导航使用“回�后重新���的边沿触发方式�
     * 防�摇杆一直压在边界时，菜单从 1 �次�跳� 5�
     */
    if ((menu_ud_raw >= REMOTE_MENU_RAW_NL_TH) && (menu_ud_raw <= REMOTE_MENU_RAW_NH_TH))
    {
      up_armed = 1U;
      down_armed = 1U;
      up_count = 0U;
      down_count = 0U;
    }
    if ((menu_lr_raw >= REMOTE_MENU_RAW_NL_TH) && (menu_lr_raw <= REMOTE_MENU_RAW_NH_TH))
    {
      left_armed = 1U;
      right_armed = 1U;
      left_count = 0U;
      right_count = 0U;
    }

    if ((nav_up != 0U) && (up_armed != 0U))
    {
      if (up_count < REMOTE_NAV_CONFIRM_TICK)
      {
        up_count++;
      }
      if (up_count >= REMOTE_NAV_CONFIRM_TICK)
      {
        handle_nav_up();
        up_armed = 0U;
        up_count = 0U;
      }
    }
    else
    {
      up_count = 0U;
    }

    if ((nav_down != 0U) && (down_armed != 0U))
    {
      if (down_count < REMOTE_NAV_CONFIRM_TICK)
      {
        down_count++;
      }
      if (down_count >= REMOTE_NAV_CONFIRM_TICK)
      {
        handle_nav_down();
        down_armed = 0U;
        down_count = 0U;
      }
    }
    else
    {
      down_count = 0U;
    }

    if ((nav_left != 0U) && (left_armed != 0U))
    {
      if (left_count < REMOTE_NAV_CONFIRM_TICK)
      {
        left_count++;
      }
      if (left_count >= REMOTE_NAV_CONFIRM_TICK)
      {
        handle_nav_left();
        left_armed = 0U;
        left_count = 0U;
      }
    }
    else
    {
      left_count = 0U;
    }

    if ((nav_right != 0U) && (right_armed != 0U))
    {
      if (right_count < REMOTE_NAV_CONFIRM_TICK)
      {
        right_count++;
      }
      if (right_count >= REMOTE_NAV_CONFIRM_TICK)
      {
        handle_nav_right();
        right_armed = 0U;
        right_count = 0U;
      }
    }
    else
    {
      right_count = 0U;
    }
  }
  else
  {
    up_armed = 1U;
    down_armed = 1U;
    left_armed = 1U;
    right_armed = 1U;
    up_count = 0U;
    down_count = 0U;
    left_count = 0U;
    right_count = 0U;
  }

  s1_prev = s1_now;
  s2_prev = s2_now;
}

void RC_Analy(void)
{
  /* [REQ-BASE] Keep 10ms periodic workflow and extend it with new features. */
  sample_live_channels();
  process_input_events();
  update_remote_output();
  NRF_SEND();
  enter_standby_if_needed();
}

void Remote_OnTelemetry(uint8_t *data, uint8_t len)
{
  /* [REQ-3] Try to extract FC voltage from telemetry if the packet already carries it. */
  g_last_telemetry_tick = SysTick_count;

  if ((len >= 7U) && (data[0] == 0xAAU) && (data[1] == 0xAAU) && (data[2] == 0xEFU) && (data[3] >= 2U))
  {
    uint8_t ack_target = data[4];
    uint8_t ack_checksum = data[5];

    if ((g_pending_runtime_cmd_active != 0U) &&
        (ack_target == g_pending_runtime_cmd_function) &&
        (ack_checksum == g_pending_runtime_cmd_checksum))
    {
      g_pending_runtime_cmd_active = 0U;
      g_pending_runtime_cmd_retries = 0U;
      g_pending_runtime_cmd_function = 0U;
      g_pending_runtime_cmd_checksum = 0U;
      if (g_pending_runtime_apply_rf != 0U)
      {
        g_cfg.rf_channel = g_pending_rf_channel;
        g_cfg.rf_addr_01 = g_pending_rf_addr_01;
        g_cfg.rf_addr_23 = g_pending_rf_addr_23;
        g_cfg.rf_addr_4 = g_pending_rf_addr_4;
        save_config_to_flash();
        apply_config();
        TX_Mode();
        g_pending_runtime_apply_rf = 0U;
      }
      else if (g_pending_runtime_kind == 3U)
      {
        save_config_to_flash();
      }
      if (g_pending_runtime_kind == 1U)
      {
        g_rf_pair_ready = 1U;
      }
      else if (g_pending_runtime_kind == 2U)
      {
        g_rf_pair_ready = 0U;
      }
      g_pending_runtime_kind = 0U;
      if (g_pending_runtime_hint != 0)
      {
        set_hint(g_pending_runtime_hint, 150);
        g_pending_runtime_hint = 0;
      }
    }
  }

  if ((len >= 6U) && (data[0] == 0xAAU) && ((data[1] == 0xAFU) || (data[1] == 0xAAU)))
  {
    uint16_t maybe_mv = (uint16_t)((data[4] << 8) | data[5]);
    if ((maybe_mv >= 3000U) && (maybe_mv <= 26000U))
    {
      g_fc_battery_mv = maybe_mv;
    }
  }
}

uint8_t Remote_IsLocked(void)
{
  return (uint8_t)(g_state == REMOTE_STATE_LOCKED);
}

static void draw_ascii_line(uint8_t row, const char *text)
{
  uint8_t buf[17];
  uint8_t cache_index = (uint8_t)(row >> 1);
  memset(buf, ' ', 16U);
  if (text != NULL)
  {
    strncpy((char *)buf, text, 16U);
  }
  buf[16] = '\0';

  /* [REQ-3 oled-opt] Only redraw a line when content actually changes. */
  if ((g_oled_cache_valid != 0U) &&
      (cache_index < 4U) &&
      (memcmp(g_oled_line_cache[cache_index], buf, 17U) == 0))
  {
    return;
  }

  /* [REQ-3][OLED-FIX] Clear both 8-pixel pages before redrawing a 16-pixel line.
   * This removes stale pixels on the right side when line lengths shrink.
   */
  OLED_Clearrow(row);
  OLED_Clearrow((uint8_t)(row + 1U));
  OLED_ShowHZ(0, row, (char *)buf);
  if (cache_index < 4U)
  {
    memcpy(g_oled_line_cache[cache_index], buf, 17U);
    g_oled_cache_valid = 1U;
  }
}

static void draw_menu_line(uint8_t row, const char *text)
{
  draw_ascii_line(row, text);
}

static void draw_lock_status_icon(uint8_t locked)
{
  static const uint8_t lock_top[8] =
  {
    0x00,0x3C,0x42,0x81,0x81,0x42,0x3C,0x00
  };
  static const uint8_t lock_bottom[8] =
  {
    0x7E,0x42,0x5A,0x5A,0x5A,0x5A,0x42,0x7E
  };
  static const uint8_t unlock_top[8] =
  {
    0x00,0x1E,0x21,0x40,0x80,0x80,0x7E,0x00
  };
  static const uint8_t unlock_bottom[8] =
  {
    0x7E,0x42,0x5A,0x5A,0x5A,0x5A,0x42,0x7E
  };
  const uint8_t *top = (locked != 0U) ? lock_top : unlock_top;
  const uint8_t *bottom = (locked != 0U) ? lock_bottom : unlock_bottom;
  uint8_t i;

  if (g_home_icon_cache == locked)
  {
    return;
  }

  /* [REQ-2][REQ-3][ICON] Bottom-center lock status icon required by the PDF. */
  OLED_Clearrow(6);
  OLED_Clearrow(7);
  OLED_Set_Pos(60, 6);
  for (i = 0; i < 8U; i++)
  {
    OLED_WR_DATA(top[i]);
  }
  OLED_Set_Pos(60, 7);
  for (i = 0; i < 8U; i++)
  {
    OLED_WR_DATA(bottom[i]);
  }
  g_home_icon_cache = locked;
}

static void clear_status_icon_area(void)
{
  /* [REQ-3][HOME-UI] Unlocked page should not show a bottom lock icon. */
  if (g_home_icon_cache != 2U)
  {
    OLED_Clearrow(6);
    OLED_Clearrow(7);
    g_home_icon_cache = 2U;
  }
}

static void draw_home_channel_badge(void)
{
  char line[8];
  uint8_t i;

  if (g_home_channel_cache == g_cfg.rf_channel)
  {
    return;
  }

  snprintf(line, sizeof(line), "CH%03u", (unsigned)g_cfg.rf_channel);

  OLED_Set_Pos(0, 6);
  for (i = 0U; i < 40U; i++)
  {
    OLED_WR_DATA(0x00);
  }
  OLED_Set_Pos(0, 7);
  for (i = 0U; i < 40U; i++)
  {
    OLED_WR_DATA(0x00);
  }
  OLED_ShowString(0, 6, (uint8_t *)line, 16);
  g_home_channel_cache = g_cfg.rf_channel;
}

static void draw_home_top_line(const char *text)
{
  draw_ascii_line(0, text);
}

static void show_voltage(uint8_t x, uint8_t row, uint16_t mv)
{
  char buf[8];

  if (mv == 0U)
  {
    OLED_ShowString(x, row, (uint8_t *)"--.-V", 16);
    return;
  }

  snprintf(buf, sizeof(buf), "%2u.%1uV", mv / 1000U, (mv % 1000U) / 100U);
  OLED_ShowString(x, row, (uint8_t *)buf, 16);
}

static void render_hint_line(void)
{
  if ((g_hint_line[0] != '\0') && (SysTick_count <= g_hint_until_tick))
  {
    draw_ascii_line(6, g_hint_line);
  }
}

static void set_hint(const char *text, uint16_t duration_tick)
{
  strncpy(g_hint_line, text, sizeof(g_hint_line) - 1U);
  g_hint_line[sizeof(g_hint_line) - 1U] = '\0';
  g_hint_until_tick = SysTick_count + duration_tick;
}

static void render_home(void)
{
  /* �文�明�
   * 首页显示规则�
   * 左上：链�状�
   * 右上：锁定时显示�机电压，解锁时优先显示�控电压
   * ��：锁�/解锁提示
   * 下部：锁定图标或提示�
   */
  char line[17];
  uint8_t rf_ok = (uint8_t)((SysTick_count - g_last_telemetry_tick) < 500U);
  uint16_t display_mv = (g_state == REMOTE_STATE_LOCKED) ? g_tx_battery_mv :
                        ((g_fc_battery_mv != 0U) ? g_fc_battery_mv : g_tx_battery_mv);
  char volt[8];

  if (display_mv != 0U)
  {
    display_mv = (uint16_t)(((uint32_t)display_mv + 50U) / 100U * 100U);
  }

  if (display_mv == 0U)
  {
    strcpy(volt, "--.-V");
  }
  else
  {
    snprintf(volt, sizeof(volt), "%2u.%1uV", display_mv / 1000U, (display_mv % 1000U) / 100U);
  }
  if ((g_home_rf_cache != rf_ok) || (g_home_display_mv_cache != display_mv))
  {
    snprintf(line, sizeof(line), "%s%s", rf_ok ? ZH_SIGNAL_OK : ZH_SIGNAL_LOST, volt);
    draw_home_top_line(line);
    g_home_rf_cache = rf_ok;
    g_home_display_mv_cache = display_mv;
  }

  if (g_state == REMOTE_STATE_LOCKED)
  {
    draw_ascii_line(2, ZH_HOLD_MENU);
    draw_ascii_line(4, "                ");
  }
  else
  {
    /* �文�明�
     * 解锁页改为静态提示�，不再实时刷四�道数�，
     * 这样�以明显降低�页�烁�
     */
    snprintf(line, sizeof(line), "PIT:%4uTHR:%4u", g_live_pitch, g_live_thr);
    draw_ascii_line(2, line);
    snprintf(line, sizeof(line), "ROL:%4uYAW:%4u", g_live_roll, g_live_yaw);
    draw_ascii_line(4, line);
  }

  if ((g_hint_line[0] != '\0') && (SysTick_count <= g_hint_until_tick))
  {
    render_hint_line();
  }
  else
  {
    if (g_state == REMOTE_STATE_LOCKED)
    {
      draw_lock_status_icon(1U);
    }
    else
    {
      draw_lock_status_icon(0U);
    }
    draw_home_channel_badge();
  }
}

static void render_menu_root(void)
{
  /* �文�明�
   * �级菜单�入口，� 5 项：
   * 1. 休眠设置
   * 2. �调�置
   * 3. 摇杆校准
   * 4. 飞控校准
   * 5. 无线设置
   */
  static const char *menu_name[MENU_ITEM_COUNT] =
  {
    "1" ZH_MENU_SLEEP,
    "2" ZH_MENU_TRIM,
    "3" ZH_MENU_STICK,
    "4" ZH_MENU_FC,
    "5" ZH_MENU_RF
  };
  uint8_t start;
  uint8_t row;
  uint8_t item;
  char line[17];

  start = (g_menu_index < 4U) ? 0U : (uint8_t)(g_menu_index - 3U);
  row = 0U;
  for (item = start; (item < MENU_ITEM_COUNT) && (row <= 6U); item++)
  {
    snprintf(line, sizeof(line), "%c%s", (item == g_menu_index) ? '>' : ' ', menu_name[item]);
    draw_menu_line(row, line);
    row = (uint8_t)(row + 2U);
  }
  while (row <= 6U)
  {
    draw_menu_line(row, "                ");
    row = (uint8_t)(row + 2U);
  }
}

static void render_menu_sleep(void)
{
  /* [REQ-4][FC-SLEEP-LINK] �文�注�
   * 1. 这里� SLEEP 现在专指“�控无操作自动上锁时间�，不是遥控器本机待机时间�
   * 2. 遥控器会把��随 NRF 控制帧一起发给�控�
   * 3. 设为 0 表示关闭飞控无操作自动上锁�
   */
  char line[17];

  draw_menu_line(0, ZH_FC_SLEEP);
  snprintf(line, sizeof(line), ZH_TIME_FMT, g_cfg.fc_sleep_seconds);
  draw_menu_line(2, line);
  draw_menu_line(4, ZH_NEVER_LOCK);
  draw_menu_line(6, ZH_SAVE_BACK);
}

static void render_menu_trim(void)
{
  /* �文�明：微调页，用于�置油门、横滚�俯仰三项偏�� */
  char line[17];

  draw_menu_line(0, ZH_MENU_TRIM);
  snprintf(line, sizeof(line), ZH_TRIM_THR_FMT, (g_trim_index == 0U) ? '>' : ' ', g_cfg.trim_thr);
  draw_menu_line(2, line);
  snprintf(line, sizeof(line), ZH_TRIM_ROL_FMT, (g_trim_index == 1U) ? '>' : ' ', g_cfg.trim_roll);
  draw_menu_line(4, line);
  snprintf(line, sizeof(line), ZH_TRIM_PIT_FMT, (g_trim_index == 2U) ? '>' : ' ', g_cfg.trim_pitch);
  draw_menu_line(6, line);
}

static void render_menu_stick_cal(void)
{
  /* �文�明：摇杆校准页，提示用户转动摇杆并实时显示当前通道量� */
  char line[17];

  draw_menu_line(0, ZH_MENU_STICK);
  snprintf(line, sizeof(line), ZH_STICK_PT_FMT, g_live_pitch, g_live_thr);
  draw_menu_line(2, line);
  snprintf(line, sizeof(line), ZH_STICK_RY_FMT, g_live_roll, g_live_yaw);
  draw_menu_line(4, line);
  draw_menu_line(6, ZH_SAVE_BACK);
}

static void render_menu_fc_cal(void)
{
  /* �文�明�
   * 飞控校准页尽量只保留必�提示，避免页面过乱�
   */
  draw_menu_line(0, ZH_MENU_FC);
  draw_menu_line(2, ZH_KEEP_LEVEL);
  draw_menu_line(4, ZH_SEND_CAL);
  draw_menu_line(6, ZH_BACK);
}

static void render_menu_rf(void)
{
  /* �文�明：无线�置页，�执�默认恢复或随机配�� */
  char line[17];

  draw_menu_line(0, ZH_MENU_RF);
  snprintf(line, sizeof(line), ZH_RF_RESET_FMT, (g_rf_index == 0U) ? '>' : ' ');
  draw_menu_line(2, line);
  snprintf(line, sizeof(line), ZH_RF_PAIR_FMT, (g_rf_index == 1U) ? '>' : ' ');
  draw_menu_line(4, line);
  draw_menu_line(6, ZH_CONFIRM_BACK);
}

void Remote_UI_Render(void)
{
  /* �文�明�
   * OLED 刷新的统�入口�
   * 这里会根�当前状��择首页或菜单页�，并尽量避免不必要的整屏重绘�
   */
  static uint32_t last_render_tick = 0xFFFFFFFFU;
  static remote_state_t last_render_state = (remote_state_t)0xFF;
  static uint8_t last_menu_index = 0xFFU;
  static uint8_t last_sleep_index = 0xFFU;
  static uint8_t last_trim_index = 0xFFU;
  static uint8_t last_rf_index = 0xFFU;
  static uint16_t last_sleep_seconds = 0xFFFFU;
  static uint16_t last_fc_sleep_seconds = 0xFFFFU;
  static int16_t last_trim_thr = 0x7FFF;
  static int16_t last_trim_roll = 0x7FFF;
  static int16_t last_trim_pitch = 0x7FFF;
  uint8_t menu_dirty = 0U;

  if ((last_render_tick != 0xFFFFFFFFU) && ((SysTick_count - last_render_tick) < 8U))
  {
    return;
  }
  last_render_tick = SysTick_count;

  /* �文�明：只有页面切换时才整屏清空，�通内容刷新尽量按行�理� */
  if (last_render_state != g_state)
  {
    OLED_Clear();
    invalidate_oled_cache();
    last_render_state = g_state;
    menu_dirty = 1U;
  }

  if (g_state == REMOTE_STATE_MENU_ROOT)
  {
    menu_dirty = (uint8_t)(menu_dirty || (last_menu_index != g_menu_index));
    last_menu_index = g_menu_index;
  }
  else if (g_state == REMOTE_STATE_MENU_SLEEP)
  {
    menu_dirty = (uint8_t)(menu_dirty ||
                           (last_sleep_index != g_sleep_index) ||
                           (last_sleep_seconds != g_cfg.sleep_seconds) ||
                           (last_fc_sleep_seconds != g_cfg.fc_sleep_seconds));
    last_sleep_index = g_sleep_index;
    last_sleep_seconds = g_cfg.sleep_seconds;
    last_fc_sleep_seconds = g_cfg.fc_sleep_seconds;
  }
  else if (g_state == REMOTE_STATE_MENU_TRIM)
  {
    menu_dirty = (uint8_t)(menu_dirty ||
                           (last_trim_index != g_trim_index) ||
                           (last_trim_thr != g_cfg.trim_thr) ||
                           (last_trim_roll != g_cfg.trim_roll) ||
                           (last_trim_pitch != g_cfg.trim_pitch));
    last_trim_index = g_trim_index;
    last_trim_thr = g_cfg.trim_thr;
    last_trim_roll = g_cfg.trim_roll;
    last_trim_pitch = g_cfg.trim_pitch;
  }
  else if (g_state == REMOTE_STATE_MENU_RF)
  {
    menu_dirty = (uint8_t)(menu_dirty || (last_rf_index != g_rf_index));
    last_rf_index = g_rf_index;
  }

  switch (g_state)
  {
    case REMOTE_STATE_LOCKED:
    case REMOTE_STATE_UNLOCKED:
      render_home();
      break;
    case REMOTE_STATE_MENU_ROOT:
      if (menu_dirty != 0U)
      {
        render_menu_root();
      }
      break;
    case REMOTE_STATE_MENU_SLEEP:
      if (menu_dirty != 0U)
      {
        render_menu_sleep();
      }
      break;
    case REMOTE_STATE_MENU_TRIM:
      if (menu_dirty != 0U)
      {
        render_menu_trim();
      }
      break;
    case REMOTE_STATE_MENU_STICK_CAL:
      render_menu_stick_cal();
      break;
    case REMOTE_STATE_MENU_FC_CAL:
      if (menu_dirty != 0U)
      {
        render_menu_fc_cal();
      }
      break;
    case REMOTE_STATE_MENU_RF:
      if (menu_dirty != 0U)
      {
        render_menu_rf();
      }
      break;
    default:
      render_home();
      break;
  }
}

static void enter_standby_if_needed(void)
{
  /* �文�明�
   * 超时休眠必须同时满足�
   * 1. 当前锁定
   * 2. 油门��
   * 3. 超过设定时间
   * 满足后关�显示并进入待机�
   */
  if ((g_state != REMOTE_STATE_LOCKED) ||
      (REMOTE_LOCAL_STANDBY_SECONDS == 0U) ||
      (g_live_thr >= REMOTE_LOCK_LOW_TH) ||
      ((SysTick_count - g_last_input_tick) < ((uint32_t)REMOTE_LOCAL_STANDBY_SECONDS * 100U)))
  {
    return;
  }

  OLED_Display_Off();
  HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(NRF24L01_CE_GPIO_Port, NRF24L01_CE_Pin, GPIO_PIN_RESET);
  NRF24L01_Write_Reg(NRF24L01_WRITE_REG + CONFIG, 0x00);
  HAL_PWR_EnableWakeUpPin(PWR_WAKEUP_PIN1);
  __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
  HAL_PWR_EnterSTANDBYMode();
}

uint8_t tx_data[32] = {0xAA, 0xAF, 0x03, 32 - 5};

void NRF_SEND(void)
{
  /* [REQ-BASE] Keep original anonymous-protocol TX frame builder. */
  uint8_t len = tx_data[3] + 4U;
  uint8_t i;

  for (i = 4U; i < 20U; i += 2U)
  {
    tx_data[i] = *((uint8_t *)&Remote + i - 3U);
    tx_data[i + 1U] = *((uint8_t *)&Remote + i - 4U);
  }

  /* [REQ-4][FC-SLEEP-LINK] 在原 0x03 遥控控制帧的空余字节里附带�控无操作休眠时间�
   * �义�明�
   * 1. 该�单位为秒�
   * 2. 数�为 0 时，表示关闭飞控无操作自动上锁�
   * 3. 飞控�收到后，会按“油门最� + 其余摇杆回中 + 超时”执行自动上锁�
   * 这样不用改原有协�框架，�控���在现有遥控帧解析后顺手�出这两�字节即可�
   */
  tx_data[20] = 0U;
  tx_data[21] = 0U;
  for (i = 22U; i < len; i++)
  {
    tx_data[i] = 0U;
  }

  tx_data[len] = 0;
  for (i = 0U; i < len; i++)
  {
    tx_data[len] += tx_data[i];
  }

  if (g_pending_runtime_cmd_active != 0U)
  {
    service_pending_runtime_command();
    return;
  }

  NRF24L01_TxPacket((uint8_t *)&tx_data, len + 1U);
}





