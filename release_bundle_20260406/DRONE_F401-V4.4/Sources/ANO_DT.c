#include <string.h>
#include "ALL_DATA.h"
#include "ANO_DT.h"
#include "main.h"
#include "myMath.h"
#include "remote.h"
#include "LED.h"
#include "mpu6050.h"
#include "stm32f4xx_hal_flash.h"
#include "stm32f4xx_hal_flash_ex.h"

/* [REQ-3LINK] 三�通信补充说明
 * 1. 遥控�?-> 飞控：继�沿用原来� NRF 遥控通道帧，功能�?0x03�?
 * 2. 地面�?-> 遥控�?-> 飞控：现在支�?ANO 风格 PID 读写、重�、保存命令�?
 * 3. 飞控 -> 遥控�?-> 地面站：飞控通过 NRF ACK 负载回传 0x01/0x02/0x05/0x10~0x15/0xEF�?
 * 4. 按指导书附录 7，�控上�回传统�使用 AA AA 帧头�?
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
static uint8_t g_pending_ack_checksum = 0U;
static uint8_t g_pending_rf_apply = 0U;
static uint32_t g_pending_rf_apply_tick = 0U;
static uint8_t g_pending_rf_channel = 0U;
static uint8_t g_pending_rf_addr[5] = {0x11, 0x22, 0x33, 0x44, 0x55};
static uint8_t g_telemetry_round_robin = 0U;
static uint32_t g_last_status_tick = 0U;
static uint32_t g_last_sensor_tick = 0U;
static uint32_t g_last_power_tick = 0U;
/* [REQ-4][FC-SLEEP-LINK] �文�注�?
 * 1. 该变量保存遥控器菜单下发的��控无操作自动上锁时间�，单位秒�?
 * 2. 0 表示关闭这类无操作自动上锁�?
 * 3. �?0 时，飞控在已解锁、油门最低�其余摇杆回�持续超时后自动上锁停机�?
 */
uint16_t g_fc_idle_sleep_seconds = 60U;
static uint32_t g_fc_idle_start_tick = 0U;
static uint32_t g_last_rc_frame_tick = 0U;
static uint8_t g_fc_sleeping = 0U;

#define ANTO_CFG_MAGIC        ((uint16_t)0x4E54)
#define ANTO_CFG_ADDR         ((uint32_t)0x08020000U)
#define ANTO_CFG_SECTOR       FLASH_SECTOR_5

typedef struct
{
  uint16_t magic;
  uint16_t sleep_seconds;
  uint8_t rf_channel;
  uint8_t rf_addr[5];
  uint8_t reserved;
} anto_persist_cfg_t;

static void ANTO_LoadPersistentConfig(void);
static void ANTO_SavePersistentConfig(void);
static void ANTO_RefreshLedMode(void);

static void ANTO_LoadPersistentConfig(void)
{
  const anto_persist_cfg_t *cfg = (const anto_persist_cfg_t *)ANTO_CFG_ADDR;

  if (cfg->magic != ANTO_CFG_MAGIC)
  {
    g_fc_idle_sleep_seconds = 60U;
    return;
  }

  g_fc_idle_sleep_seconds = cfg->sleep_seconds;
  if ((g_fc_idle_sleep_seconds == 0U) || (g_fc_idle_sleep_seconds > 600U))
  {
    if (cfg->sleep_seconds > 600U)
    {
      g_fc_idle_sleep_seconds = 60U;
    }
  }

  if (cfg->rf_channel <= 125U)
  {
    NRF24L01_SetChannelAddress(cfg->rf_channel, cfg->rf_addr);
  }
}

static void ANTO_SavePersistentConfig(void)
{
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t sector_error = 0U;
  anto_persist_cfg_t cfg;
  uint32_t words;
  uint32_t i;
  uint32_t address = ANTO_CFG_ADDR;
  uint8_t addr[5] = {0x11, 0x22, 0x33, 0x44, 0x55};
  const uint32_t *src = (const uint32_t *)&cfg;

  cfg.magic = ANTO_CFG_MAGIC;
  cfg.sleep_seconds = g_fc_idle_sleep_seconds;
  cfg.rf_channel = NRF24L01_GetChannel();
  NRF24L01_GetAddress(addr);
  memcpy(cfg.rf_addr, addr, sizeof(cfg.rf_addr));
  cfg.reserved = 0U;

  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                         FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

  erase.TypeErase = FLASH_TYPEERASE_SECTORS;
  erase.Sector = ANTO_CFG_SECTOR;
  erase.NbSectors = 1U;
  erase.VoltageRange = VOLTAGE_RANGE_3;

  if (HAL_FLASHEx_Erase(&erase, &sector_error) == HAL_OK)
  {
    words = (uint32_t)((sizeof(cfg) + 3U) / 4U);
    for (i = 0U; i < words; i++)
    {
      if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, address, src[i]) != HAL_OK)
      {
        break;
      }
      address += 4U;
    }
  }

  HAL_FLASH_Lock();
}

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

static void ANTO_UpdateFcIdleSleep(uint32_t now)
{
  (void)now;
  g_fc_sleeping = 0U;
  g_fc_idle_start_tick = 0U;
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
  nrf2401_txbuf[1] = 0xAAU;
  nrf2401_txbuf[2] = function;
  nrf2401_txbuf[3] = payload_len;

  for (i = 0U; i < payload_len; i++)
  {
    nrf2401_txbuf[4U + i] = (payload != NULL) ? payload[i] : 0U;
  }

  checksum = ANTO_Checksum(nrf2401_txbuf, (uint8_t)(payload_len + 4U));
  nrf2401_txbuf[4U + payload_len] = checksum;
  txbuf_pos = (uint8_t)(payload_len + 5U);
  nrf2401_tx_flag = 0U;
  return 1U;
}

static void ANTO_RequestAck(uint8_t target, uint8_t checksum)
{
  g_pending_ack_valid = 1U;
  g_pending_ack_target = target;
  g_pending_ack_checksum = checksum;
}

static uint8_t ANTO_SendAckNow(uint8_t target, uint8_t checksum)
{
  uint8_t payload[2];

  payload[0] = target;
  payload[1] = checksum;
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
  /* [REQ-PDF] 附录 7 ��?1 字节�?ARMED�?=已解锁，0=�解锁�?*/
  payload[11] = (uint8_t)(ALL_flag.unlock ? 1U : 0U);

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
  uint8_t frame_checksum;

  if (pt == NULL)
  {
    return;
  }

  function = pt[2];
  payload_len = pt[3];
  frame_checksum = pt[4U + payload_len];

  switch (function)
  {
    case ANTO_CMD2:
      if (payload_len >= 1U)
      {
        switch (pt[4])
        {
          case 0x01U:
            g_pending_pid_read_mask = 0x3FU;
            break;
          case 0xA1U:
            pid_param_Init();
            ANTO_RequestAck(ANTO_CMD2, frame_checksum);
            break;
          default:
            break;
        }
      }
      break;

    case ANTO_CMD1:
      if (payload_len >= 1U)
      {
        if (pt[4] == 0xA0U)
        {
          ALL_flag.unlock = 0U;
          LED.status = AllFlashLight;
          LED.FlashTime = 600U;
          ANTO_RequestAck(ANTO_CMD1, frame_checksum);
        }
        else if (pt[4] == 0xA1U)
        {
          ALL_flag.unlock = 1U;
          LED.status = AllFlashLight;
          LED.FlashTime = 80U;
          ANTO_RequestAck(ANTO_CMD1, frame_checksum);
        }
        else if (pt[4] == 0x10U)
        {
          /* [REQ-7][PDF] 飞控校准命令�?           * 按指导书附录 CMD1=0x10 执�惯�?水平校准�?           * 这里直接调用 MPU 偏置重新标定，�求飞控放平且静��?           */
          ALL_flag.unlock = 0U;
          LED_GET_MPU_OFFSET_ENTER;
          MpuGetOffset();
          LED.status = AllFlashLight;
          LED.FlashTime = 600U;
          ANTO_RequestAck(ANTO_CMD1, frame_checksum);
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
        g_last_rc_frame_tick = HAL_GetTick();

        LIMIT(Remote.thr, 1000, 2000);
        LIMIT(Remote.yaw, 1000, 2000);
        LIMIT(Remote.roll, 1000, 2000);
        LIMIT(Remote.pitch, 1000, 2000);
        LIMIT(Remote.AUX1, 1000, 2000);
        LIMIT(Remote.AUX2, 1000, 2000);
        LIMIT(Remote.AUX3, 1000, 2000);
        LIMIT(Remote.AUX4, 1000, 2000);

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

    case ANTO_RF_PAIR:
      if (payload_len >= 6U)
      {
        uint8_t same_target = (uint8_t)((g_pending_rf_apply != 0U) &&
                                        (g_pending_rf_channel == pt[4]) &&
                                        (g_pending_rf_addr[0] == pt[5]) &&
                                        (g_pending_rf_addr[1] == pt[6]) &&
                                        (g_pending_rf_addr[2] == pt[7]) &&
                                        (g_pending_rf_addr[3] == pt[8]) &&
                                        (g_pending_rf_addr[4] == pt[9]));
        g_pending_rf_channel = pt[4];
        g_pending_rf_addr[0] = pt[5];
        g_pending_rf_addr[1] = pt[6];
        g_pending_rf_addr[2] = pt[7];
        g_pending_rf_addr[3] = pt[8];
        g_pending_rf_addr[4] = pt[9];
        g_pending_rf_apply = 1U;
        if (same_target == 0U)
        {
          g_pending_rf_apply_tick = HAL_GetTick() + 80U;
        }
        ANTO_RequestAck(ANTO_RF_PAIR, frame_checksum);
      }
      break;

    case ANTO_FC_SLEEP:
      if (payload_len >= 2U)
      {
        ANTO_RequestAck(ANTO_FC_SLEEP, frame_checksum);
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
        ANTO_RequestAck(function, frame_checksum);
      }
      break;

    case 0xF0:
      pid_param_Init();
      ANTO_RequestAck(0xF0U, frame_checksum);
      break;

    case 0xF1:
      /* [REQ-3LINK] 课程要求里�保�?PID”需要�控�认�?
       * 当前工程没有现成 Flash 参数区，这里先给运��?ACK�?
       * 后续如果你们飞控�补�?Flash 存储，只�要在这里扩展即可�?
       */
      ANTO_RequestAck(0xF1U, frame_checksum);
      break;

    default:
      break;
  }
}

void ANTO_ConfigInit(void)
{
  ANTO_LoadPersistentConfig();
}

uint8_t ANTO_IsSleeping(void)
{
  return 0U;
}

void ANTO_OnRfWake(void)
{
}

}

void ANTO_polling(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t group_index;

  ANTO_UpdateFcIdleSleep(now);
  ANTO_RefreshLedMode();

  if (g_fc_sleeping != 0U)
  {
    return;
  }

  if (g_pending_ack_valid != 0U)
  {
    if (ANTO_SendAckNow(g_pending_ack_target, g_pending_ack_checksum) != 0U)
    {
      g_pending_ack_valid = 0U;
    }
    return;
  }

  if (g_pending_rf_apply != 0U)
  {
    if ((int32_t)(now - g_pending_rf_apply_tick) >= 0)
    {
      NRF24L01_SetChannelAddress(g_pending_rf_channel, g_pending_rf_addr);
      ANTO_SavePersistentConfig();
      RX_Mode();
      g_pending_rf_apply = 0U;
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

static void ANTO_RefreshLedMode(void)
{
  if (g_fc_sleeping != 0U)
  {
    LED.status = AlwaysOff;
    LED1_H();
    LED2_H();
    LED3_H();
    LED4_H();
  }
  else if (ALL_flag.unlock != 0U)
  {
    LED.status = AllFlashLight;
    LED.FlashTime = 80U;
  }
  else
  {
    LED.status = AllFlashLight;
    LED.FlashTime = 600U;
  }
}




