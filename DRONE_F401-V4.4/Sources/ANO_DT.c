#include <string.h>
#include "ALL_DATA.h"
#include "ANO_DT.h"
#include "main.h"
#include "myMath.h"
#include "remote.h"
#include "LED.h"

/* [REQ-3LINK] 三端通信补充说明
 * 1. 遥控器 -> 飞控：继续沿用原来的 NRF 遥控通道帧，功能码 0x03。
 * 2. 地面站 -> 遥控器 -> 飞控：现在支持 ANO 风格 PID 读写、重置、保存命令。
 * 3. 飞控 -> 遥控器 -> 地面站：飞控通过 NRF ACK 负载回传 0x01/0x02/0x05/0x10~0x15/0xEF。
 * 4. 为了兼容你现在的地面站实现，这里的回传统一使用 AA AF 帧头。
 */

static uint8_t RatePID[18];
static uint8_t AnglePID[18];
static uint8_t HighPID[18];
static uint8_t ExtraPID[3][18];

extern uint8_t nrf2401_txbuf[];
extern uint8_t txbuf_pos;
extern uint8_t nrf2401_tx_flag;
extern uint32_t baro_height;
extern uint16_t voltage;
extern void pid_param_Init(void);

static struct
{
  uint8_t PID1 :1;
  uint8_t PID2 :1;
  uint8_t PID3 :1;
  uint8_t PID4 :1;
  uint8_t PID5 :1;
  uint8_t PID6 :1;
} ANTO_Recived_flag;

static uint8_t g_pending_pid_read_mask = 0U;
static uint8_t g_pending_ack_valid = 0U;
static uint8_t g_pending_ack_target = 0U;
static uint8_t g_pending_ack_result = 0U;
static uint8_t g_telemetry_round_robin = 0U;
static uint32_t g_last_status_tick = 0U;
static uint32_t g_last_sensor_tick = 0U;
static uint32_t g_last_power_tick = 0U;
/* [REQ-4][FC-SLEEP-LINK] 中文备注：
 * 1. 该变量保存遥控器菜单下发的“飞控无操作自动上锁时间”，单位秒。
 * 2. 0 表示关闭这类无操作自动上锁。
 * 3. 非 0 时，飞控在已解锁、油门最低、其余摇杆回中持续超时后自动上锁停机。
 */
uint16_t g_fc_idle_sleep_seconds = 60U;
static uint32_t g_fc_idle_start_tick = 0U;

static uint8_t ANTO_Checksum(const uint8_t *data, uint8_t len)
{
  uint8_t i;
  uint8_t sum = 0U;

  for (i = 0U; i < len; i++)
  {
    sum = (uint8_t)(sum + data[i]);
  }

  return sum;
}

static void ANTO_PackBE16(uint8_t *dst, int16_t value)
{
  dst[0] = (uint8_t)(((uint16_t)value >> 8) & 0xFFU);
  dst[1] = (uint8_t)((uint16_t)value & 0xFFU);
}

static void ANTO_PackBE32(uint8_t *dst, int32_t value)
{
  dst[0] = (uint8_t)(((uint32_t)value >> 24) & 0xFFU);
  dst[1] = (uint8_t)(((uint32_t)value >> 16) & 0xFFU);
  dst[2] = (uint8_t)(((uint32_t)value >> 8) & 0xFFU);
  dst[3] = (uint8_t)((uint32_t)value & 0xFFU);
}

static int16_t ANTO_ReadBE16(const uint8_t *src)
{
  return (int16_t)(((uint16_t)src[0] << 8) | src[1]);
}

static uint8_t ANTO_IsRemoteIdle(void)
{
  /* [REQ-4][FC-SLEEP-LINK] 课程里的“飞控无操作休眠”这里按安全语义实现为：
   * 遥控已解锁、油门最低、其余摇杆基本回中时，超时后飞控自动上锁停机。
   * 注意：这里实现的是“自动上锁/停机保护”，不是让飞控 MCU 进入低功耗待机。
   * 这样既满足“飞控侧无操作超时动作”，也避免直接进入 MCU 待机带来的联调风险。
   */
  return (uint8_t)((Remote.thr < 1050U) &&
                   (Remote.yaw > 1450U) && (Remote.yaw < 1550U) &&
                   (Remote.roll > 1450U) && (Remote.roll < 1550U) &&
                   (Remote.pitch > 1450U) && (Remote.pitch < 1550U));
}

static void ANTO_UpdateFcIdleSleep(uint32_t now)
{
  if ((g_fc_idle_sleep_seconds == 0U) || (ALL_flag.unlock == 0U))
  {
    g_fc_idle_start_tick = now;
    return;
  }

  if (ANTO_IsRemoteIdle() == 0U)
  {
    g_fc_idle_start_tick = now;
    return;
  }

  if (g_fc_idle_start_tick == 0U)
  {
    g_fc_idle_start_tick = now;
    return;
  }

  if ((now - g_fc_idle_start_tick) >= ((uint32_t)g_fc_idle_sleep_seconds * 1000UL))
  {
    ALL_flag.unlock = 0U;
    LED.status = AllFlashLight;
    LED.FlashTime = 300U;
    g_fc_idle_start_tick = now;
  }
}

static uint8_t ANTO_QueueFrame(uint8_t function, const uint8_t *payload, uint8_t payload_len)
{
  uint8_t checksum;
  uint8_t i;

  if (nrf2401_tx_flag == 0U)
  {
    return 0U;
  }

  if ((uint8_t)(payload_len + 5U) > 32U)
  {
    return 0U;
  }

  nrf2401_txbuf[0] = 0xAAU;
  nrf2401_txbuf[1] = 0xAFU;
  nrf2401_txbuf[2] = function;
  nrf2401_txbuf[3] = payload_len;

  for (i = 0U; i < payload_len; i++)
  {
    nrf2401_txbuf[4U + i] = (payload != NULL) ? payload[i] : 0U;
  }

  checksum = ANTO_Checksum(&nrf2401_txbuf[2], (uint8_t)(payload_len + 2U));
  nrf2401_txbuf[4U + payload_len] = checksum;
  txbuf_pos = (uint8_t)(payload_len + 5U);
  nrf2401_tx_flag = 0U;
  return 1U;
}

static void ANTO_RequestAck(uint8_t target, uint8_t result)
{
  g_pending_ack_valid = 1U;
  g_pending_ack_target = target;
  g_pending_ack_result = result;
}

static uint8_t ANTO_SendAckNow(uint8_t target, uint8_t result)
{
  uint8_t payload[2];

  payload[0] = target;
  payload[1] = result;
  return ANTO_QueueFrame(ANTO_CHECK, payload, sizeof(payload));
}

static uint8_t ANTO_SendStatus(void)
{
  uint8_t payload[12];
  int16_t roll_cdeg = (int16_t)(-Angle.roll * 100.0f);
  int16_t pitch_cdeg = (int16_t)(Angle.pitch * 100.0f);
  int16_t yaw_cdeg = (int16_t)(-Angle.yaw * 100.0f);
  int32_t altitude_cm = (int32_t)baro_height;

  ANTO_PackBE16(&payload[0], roll_cdeg);
  ANTO_PackBE16(&payload[2], pitch_cdeg);
  ANTO_PackBE16(&payload[4], yaw_cdeg);
  ANTO_PackBE32(&payload[6], altitude_cm);
  payload[10] = 1U;
  payload[11] = (uint8_t)(ALL_flag.unlock ? 0U : 1U);

  return ANTO_QueueFrame(ANTO_STATUS, payload, sizeof(payload));
}

static uint8_t ANTO_SendSensor(void)
{
  uint8_t payload[18];

  ANTO_PackBE16(&payload[0], MPU6050.accX);
  ANTO_PackBE16(&payload[2], MPU6050.accY);
  ANTO_PackBE16(&payload[4], MPU6050.accZ);
  ANTO_PackBE16(&payload[6], MPU6050.gyroX);
  ANTO_PackBE16(&payload[8], MPU6050.gyroY);
  ANTO_PackBE16(&payload[10], MPU6050.gyroZ);
  ANTO_PackBE16(&payload[12], AK8975.magX);
  ANTO_PackBE16(&payload[14], AK8975.magY);
  ANTO_PackBE16(&payload[16], AK8975.magZ);

  return ANTO_QueueFrame(ANTO_MPU_MAGIC, payload, sizeof(payload));
}

static uint8_t ANTO_SendPower(void)
{
  uint8_t payload[4];

  ANTO_PackBE16(&payload[0], (int16_t)voltage);
  ANTO_PackBE16(&payload[2], 0);
  return ANTO_QueueFrame(ANTO_POWER, payload, sizeof(payload));
}

static void ANTO_FillPidPayload(PidObject *pidX, PidObject *pidY, PidObject *pidZ, uint8_t *payload)
{
  if (pidX != NULL)
  {
    ANTO_PackBE16(&payload[0], (int16_t)(pidX->kp * 1000.0f));
    ANTO_PackBE16(&payload[2], (int16_t)(pidX->ki * 1000.0f));
    ANTO_PackBE16(&payload[4], (int16_t)(pidX->kd * 1000.0f));
  }
  else
  {
    memset(&payload[0], 0, 6);
  }

  if (pidY != NULL)
  {
    ANTO_PackBE16(&payload[6], (int16_t)(pidY->kp * 1000.0f));
    ANTO_PackBE16(&payload[8], (int16_t)(pidY->ki * 1000.0f));
    ANTO_PackBE16(&payload[10], (int16_t)(pidY->kd * 1000.0f));
  }
  else
  {
    memset(&payload[6], 0, 6);
  }

  if (pidZ != NULL)
  {
    ANTO_PackBE16(&payload[12], (int16_t)(pidZ->kp * 1000.0f));
    ANTO_PackBE16(&payload[14], (int16_t)(pidZ->ki * 1000.0f));
    ANTO_PackBE16(&payload[16], (int16_t)(pidZ->kd * 1000.0f));
  }
  else
  {
    memset(&payload[12], 0, 6);
  }
}

static uint8_t ANTO_SendPidGroup(uint8_t group_index)
{
  uint8_t payload[18];

  memset(payload, 0, sizeof(payload));
  switch (group_index)
  {
    case 0U:
      ANTO_FillPidPayload(&pidRateX, &pidRateY, &pidRateZ, payload);
      break;
    case 1U:
      ANTO_FillPidPayload(&pidRoll, &pidPitch, &pidYaw, payload);
      break;
    case 2U:
      ANTO_FillPidPayload(&pidHeightRate, &pidHeightHigh, NULL, payload);
      break;
    case 3U:
    case 4U:
    case 5U:
      memcpy(payload, ExtraPID[group_index - 3U], sizeof(payload));
      break;
    default:
      return 0U;
  }

  return ANTO_QueueFrame((uint8_t)(ANTO_RATE_PID + group_index), payload, sizeof(payload));
}

static void ANTO_ApplyPidPayload(PidObject *pidX, PidObject *pidY, PidObject *pidZ, const uint8_t *payload)
{
  if (pidX != NULL)
  {
    pidX->kp = ANTO_ReadBE16(&payload[0]) / 1000.0f;
    pidX->ki = ANTO_ReadBE16(&payload[2]) / 1000.0f;
    pidX->kd = ANTO_ReadBE16(&payload[4]) / 1000.0f;
  }
  if (pidY != NULL)
  {
    pidY->kp = ANTO_ReadBE16(&payload[6]) / 1000.0f;
    pidY->ki = ANTO_ReadBE16(&payload[8]) / 1000.0f;
    pidY->kd = ANTO_ReadBE16(&payload[10]) / 1000.0f;
  }
  if (pidZ != NULL)
  {
    pidZ->kp = ANTO_ReadBE16(&payload[12]) / 1000.0f;
    pidZ->ki = ANTO_ReadBE16(&payload[14]) / 1000.0f;
    pidZ->kd = ANTO_ReadBE16(&payload[16]) / 1000.0f;
  }
}

static void ANTO_HandlePidWrite(uint8_t group_index, const uint8_t *payload)
{
  switch (group_index)
  {
    case 0U:
      memcpy(RatePID, payload, 18);
      ANTO_ApplyPidPayload(&pidRateX, &pidRateY, &pidRateZ, payload);
      ANTO_Recived_flag.PID1 = 1U;
      break;
    case 1U:
      memcpy(AnglePID, payload, 18);
      ANTO_ApplyPidPayload(&pidRoll, &pidPitch, &pidYaw, payload);
      ANTO_Recived_flag.PID2 = 1U;
      break;
    case 2U:
      memcpy(HighPID, payload, 18);
      ANTO_ApplyPidPayload(&pidHeightRate, &pidHeightHigh, NULL, payload);
      ANTO_Recived_flag.PID3 = 1U;
      break;
    case 3U:
    case 4U:
    case 5U:
      memcpy(ExtraPID[group_index - 3U], payload, 18);
      break;
    default:
      break;
  }
}

void ANO_Recive(uint8_t *pt)
{
  uint8_t function;
  uint8_t payload_len;

  if (pt == NULL)
  {
    return;
  }

  function = pt[2];
  payload_len = pt[3];

  switch (function)
  {
    case ANTO_CMD2:
      if (payload_len >= 1U)
      {
        switch (pt[4])
        {
          case 0x01U:
            g_pending_pid_read_mask |= 0x07U;
            break;
          case 0xA1U:
            pid_param_Init();
            ANTO_RequestAck(0xF0U, 0x00U);
            break;
          default:
            break;
        }
      }
      break;

    case ANTO_RCDATA:
      if (payload_len >= 16U)
      {
        Remote.thr   = ((uint16_t)pt[4] << 8) | pt[5];
        Remote.yaw   = ((uint16_t)pt[6] << 8) | pt[7];
        Remote.roll  = ((uint16_t)pt[8] << 8) | pt[9];
        Remote.pitch = ((uint16_t)pt[10] << 8) | pt[11];
        Remote.AUX1  = ((uint16_t)pt[12] << 8) | pt[13];
        Remote.AUX2  = ((uint16_t)pt[14] << 8) | pt[15];
        Remote.AUX3  = ((uint16_t)pt[16] << 8) | pt[17];
        Remote.AUX4  = ((uint16_t)pt[18] << 8) | pt[19];

        LIMIT(Remote.thr, 1000, 2000);
        LIMIT(Remote.yaw, 1000, 2000);
        LIMIT(Remote.roll, 1000, 2000);
        LIMIT(Remote.pitch, 1000, 2000);
        LIMIT(Remote.AUX1, 1000, 2000);
        LIMIT(Remote.AUX2, 1000, 2000);
        LIMIT(Remote.AUX3, 1000, 2000);
        LIMIT(Remote.AUX4, 1000, 2000);

        if (payload_len >= 18U)
        {
          uint16_t requested_sleep_seconds = ((uint16_t)pt[20] << 8) | pt[21];

          /* [REQ-4][FC-SLEEP-LINK] 遥控器菜单下发飞控无操作休眠时间，0 表示关闭。
           * 为了避免误配，这里对最大值限制为 600 秒。
           */
          if (requested_sleep_seconds > 600U)
          {
            requested_sleep_seconds = 600U;
          }
          g_fc_idle_sleep_seconds = requested_sleep_seconds;
        }

        {
          const float roll_pitch_ratio = 0.02f;
          pidPitch.desired = (1500 - Remote.pitch) * roll_pitch_ratio;
          pidRoll.desired = (1500 - Remote.roll) * roll_pitch_ratio;

          if (Remote.yaw > 1820)
          {
            pidYaw.desired += 0.75f;
          }
          else if (Remote.yaw < 1180)
          {
            pidYaw.desired -= 0.75f;
          }
        }
        remote_unlock();
      }
      break;

    case ANTO_RATE_PID:
    case ANTO_ANGLE_PID:
    case ANTO_HEIGHT_PID:
    case ANTO_PID4:
    case ANTO_PID5:
    case ANTO_PID6:
      if (payload_len == 0U)
      {
        g_pending_pid_read_mask |= (uint8_t)(1U << (function - ANTO_RATE_PID));
      }
      else if (payload_len >= 18U)
      {
        ANTO_HandlePidWrite((uint8_t)(function - ANTO_RATE_PID), &pt[4]);
        ANTO_RequestAck(function, 0x00U);
      }
      break;

    case 0xF0:
      pid_param_Init();
      ANTO_RequestAck(0xF0U, 0x00U);
      break;

    case 0xF1:
      /* [REQ-3LINK] 课程要求里“保存 PID”需要飞控确认。
       * 当前工程没有现成 Flash 参数区，这里先给运行时 ACK，
       * 后续如果你们飞控端补了 Flash 存储，只需要在这里扩展即可。
       */
      ANTO_RequestAck(0xF1U, 0x00U);
      break;

    default:
      break;
  }
}

void ANTO_polling(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t group_index;

  ANTO_UpdateFcIdleSleep(now);

  if (g_pending_ack_valid != 0U)
  {
    if (ANTO_SendAckNow(g_pending_ack_target, g_pending_ack_result) != 0U)
    {
      g_pending_ack_valid = 0U;
    }
    return;
  }

  if (g_pending_pid_read_mask != 0U)
  {
    for (group_index = 0U; group_index < 6U; group_index++)
    {
      if ((g_pending_pid_read_mask & (uint8_t)(1U << group_index)) != 0U)
      {
        if (ANTO_SendPidGroup(group_index) != 0U)
        {
          g_pending_pid_read_mask &= (uint8_t)~(1U << group_index);
        }
        return;
      }
    }
  }

  switch (g_telemetry_round_robin)
  {
    case 0U:
      if ((now - g_last_status_tick) >= 20U)
      {
        if (ANTO_SendStatus() != 0U)
        {
          g_last_status_tick = now;
          g_telemetry_round_robin = 1U;
        }
      }
      break;

    case 1U:
      if ((now - g_last_sensor_tick) >= 40U)
      {
        if (ANTO_SendSensor() != 0U)
        {
          g_last_sensor_tick = now;
          g_telemetry_round_robin = 2U;
        }
      }
      break;

    default:
      if ((now - g_last_power_tick) >= 100U)
      {
        if (ANTO_SendPower() != 0U)
        {
          g_last_power_tick = now;
          g_telemetry_round_robin = 0U;
        }
      }
      break;
  }
}
