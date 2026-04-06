/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2021 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
/* æ–°åžè´æ˜Žï¼?
 * ADC_ConvertedValue ä»ŽåŽŸæ¥çš„ 4 è·æ‘‡æ†æ‰©å±•ä¸ 5 è·ï¼
 * æœ?åŽä¸€é¡¹ç”¨äºŽææµ‹é¥æŽ§å™¨æœæœºç”µæ± ç”µåŽ‹ï¼Œä¾ OLED é¦–é¡µæ˜¾ç¤ºã€?
 */
extern uint32_t SysTick_count;
extern uint16_t ADC_ConvertedValue[5];
extern _st_Remote Remote;
uint8_t RC_rxData[32];
uint8_t rxlen=0;

uint8_t nrf2401_tx_flag=0;
uint8_t nrf2401_buf[33];
uint8_t buf_pos=0;

#define FC_USB_MIRROR_QUEUE_DEPTH 32U
static uint8_t g_fc_usb_queue[FC_USB_MIRROR_QUEUE_DEPTH][32];
static uint8_t g_fc_usb_queue_len[FC_USB_MIRROR_QUEUE_DEPTH];
static uint8_t g_fc_usb_queue_head = 0U;
static uint8_t g_fc_usb_queue_tail = 0U;
static uint32_t g_last_fc_rx_tick = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static void Queue_FC_Frame_ToUsb(const uint8_t *frame, uint8_t frame_len)
{
  uint8_t next_tail;
  uint8_t priority_frame;

  if ((frame == NULL) || (frame_len == 0U) || (frame_len > 32U))
  {
    return;
  }

  priority_frame = (uint8_t)((frame_len >= 3U) &&
                             ((frame[2] >= 0x10U && frame[2] <= 0x15U) || (frame[2] == 0xEFU)));

  next_tail = (uint8_t)((g_fc_usb_queue_tail + 1U) % FC_USB_MIRROR_QUEUE_DEPTH);
  if (next_tail == g_fc_usb_queue_head)
  {
    if (priority_frame != 0U)
    {
      g_fc_usb_queue_head = (uint8_t)((g_fc_usb_queue_head + 1U) % FC_USB_MIRROR_QUEUE_DEPTH);
    }
    else
    {
      return;
    }
  }

  memcpy(g_fc_usb_queue[g_fc_usb_queue_tail], frame, frame_len);
  g_fc_usb_queue_len[g_fc_usb_queue_tail] = frame_len;
  g_fc_usb_queue_tail = next_tail;
}

static void Flush_FC_Frame_ToUsb(void)
{
  uint8_t len;
  uint8_t flush_guard = 0U;

  if ((g_fc_usb_queue_head == g_fc_usb_queue_tail) || (CDC_IsConfigured_FS() == 0U))
  {
    return;
  }

  while ((g_fc_usb_queue_head != g_fc_usb_queue_tail) && (flush_guard++ < FC_USB_MIRROR_QUEUE_DEPTH))
  {
    len = g_fc_usb_queue_len[g_fc_usb_queue_head];
    if (CDC_Transmit_FS(g_fc_usb_queue[g_fc_usb_queue_head], len) != USBD_OK)
    {
      break;
    }
    g_fc_usb_queue_head = (uint8_t)((g_fc_usb_queue_head + 1U) % FC_USB_MIRROR_QUEUE_DEPTH);
  }
}

void Bridge_Command_Byte(uint8_t revdata)
{
  if (buf_pos < TX_PLOAD_WIDTH)
  {
    nrf2401_buf[buf_pos++] = revdata;
    if (buf_pos == TX_PLOAD_WIDTH)
    {
      nrf2401_tx_flag = 1;
    }
  }
}

/* [REQ-USB] µ±ÉÏÎ»»úÒ»Ö¡ÃüÁî·¢ËÍÍê±ÏÊ±£¬Í¨ÖªÖ÷Ñ­»·×öÍêÕûÖ¡ÅÐ¶Ï¡£ */
void Bridge_Command_Frame_End(void)
{
  nrf2401_tx_flag = 1;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{ //uint8_t sta;
  if(GPIO_Pin==NRF24L01_IRQ_Pin)
  { 
    //sta=NRF24L01_Read_Reg(STATUS);  //è¯»å–çŠ¶æ?å¯„å­˜å™¨çš„å??
    //if(sta&RX_OK) //æ”¶åˆ°æ•°æ® 
    {
      rxlen=NRF24L01_RxPacket(RC_rxData);
      if(rxlen>0) //NRF24L01æ”¶åˆ°é£žæŽ§æ¿è¿”å›žçš„æ•°æ®
      {
        /* æ–°åžåŠŸèƒ½è´æ˜Žï¼?
         * è¿™é‡Œæ˜é£žæŽ§å›žä¼ è¿›å…¥é¥æŽ§å™ UI çš„å”¯ä¸?å…¥å£ã€?
         * åŽç»­é¦–é¡µå³ä¸Šè§’ç”µåŽ‹ã?é“¾è·çŠ¶æã?æç¤ºä¿¡æéƒ½ä»Žè¿™é‡Œæ›´æ–°??
         */
        Remote_OnTelemetry(RC_rxData,rxlen);
        g_last_fc_rx_tick = SysTick_count;
        /* [REQ-USB] ½«·É¿Ø»Ø´«Í¬²½¾µÏñµ½°åÔØ USB CDC£¬
         * ÉÏÎ»»úÔÚ´®¿ÚÄ£Ê½ÏÂ¼´¿ÉÖ±½Ó¶ÁÈ¡Í¬ÑùµÄÊý¾ÝÖ¡¡£
         */
        Queue_FC_Frame_ToUsb(RC_rxData, rxlen);
        /* åŽŸä¸²å£é?ä¼ ä¿ç•™ï¼Œæ–¹ä¾¿ç»§ç»è°ƒè¯•é£žæŽ§å›žå? */
        send_char_array(&huart1,RC_rxData,rxlen);
        rxlen=0;
      }
    }
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  //*
  __ADC_ENABLE(&hadc1);
  /* æ–°åžåŠŸèƒ½è´æ˜Žï¼?
   * DMA çŽ°åœ¨ä¸?å…±é‡‡ 5 è·ï¼
   * 1. 4 è·æ‘‡æ? ADC
   * 2. 1 è·æœæœºç”µæ± ææµ? ADC
   * è¿™æ ·é¦–é¡µå°±èƒ½æ˜¾ç¤ºé¥æŽ§å™¨æœ¬æœºç”µåŽ‹ã??
   */
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)&ADC_ConvertedValue, 5);  //4è·æ‘‡æ? + 1è·ç”µæ± æ£æµ?
  while(NRF24L01_Check())//æ£?æµ‹ä¸åˆ?24L01
  {
    HAL_GPIO_TogglePin(LED1_GPIO_Port,LED1_Pin);//åˆ‡æ¢LEDççš„çŠ¶??
    HAL_Delay(250);//å»¶æ—¶250ms
  }
  /* æ–°åžåŠŸèƒ½è´æ˜Žï¼?
   * RC_INIT() å†…éƒ¨ä¼šå®Œæˆï¼š
   * 1. ä¸Šç”µé»˜è¤é”å®
   * 2. èœå•å‚æ•°æ¢å
   * 3. å¾è°ƒå‚æ•°æ¢å¤
   * 4. æ— çº¿é¢‘é“å’Œåœ°å?æ¢å
   * 5. æ‘‡æ†æ ¡å‡†å‚æ•°æ¢å
   * ä¿æŒåŽŸå·¥ç¨‹åˆå§‹åŒ–é¡ºåºä¸å˜ï¼Œåªåœ¨åŽŸæ¡†æž¶ä¸Šè¡¥åŠŸèƒ½ã€?
   */
  RC_INIT();
  TX_Mode();//NRF24L01é…ç½®ä¸ºå‘é€æ¨¡å¼?
 
  //*
  OLED_Init();  //åˆå‹åŒ–oledå±å¹•
  OLED_Display_On();//å¼?å¯OLEDæ˜¾ç¤º
  OLED_Clear();//æ¸…å±
  // */
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE); //ä½¿èƒ½ä¸²å£1çš„æŽ¥æ”¶ä¸­æ–ï¼Œä¸­æ–å¤„ç†åœ¨stm32f4xx_it.cæ–‡ä»¶USART1_IRQHandlerå‡½æ•°ä¸?
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE); //ä½¿èƒ½ä¸²å£1çš„ç©ºé—²ä¸­æ–ï¼Œä¸­æ–å¤„ç†åœ¨stm32f4xx_it.cæ–‡ä»¶USART1_IRQHandlerå‡½æ•°ä¸?

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  { 
    /* æ–°åžåŠŸèƒ½è´æ˜Žï¼?
     * OLED çš„é–é¡µ?é”å®šé¡µã€ä¸€çº§èœå•ã?äºŒçº§èœå•ç»Ÿä¸?ä»Žè¿™é‡Œåˆ·æ–°ï¼Œ
     * ä¸»å¾ªçŽä¸å†æ•£è½å¤šå„æ˜¾ç¤ºä»£ç ï¼Œä¾¿äºŽç»´æŠ¤çŠ¶æ?æœºã€?
     */
    Remote_UI_Render();
    Flush_FC_Frame_ToUsb();
    if(nrf2401_tx_flag==1)
    { 
      nrf2401_tx_flag=0;
      /* [REQ-GS] µØÃæÕ¾ÃüÁîÊ¹ÓÃ ANO ·¢ËÍÍ· AA AA£¬
       * Ô­Ò£¿ØÍ¨µÀÖ¡ÈÔÊÇ AA AF£¬Òò´ËÕâÀïÍ¬Ê±¼æÈÝÁ½ÖÖÖ¡Í·¡£
       */
      if((nrf2401_buf[0]==0xAA)&&((nrf2401_buf[1]==0xAF)||(nrf2401_buf[1]==0xAA)))
      {
        /* [REQ-GS] ¿Î³ÌÉè¼ÆÒªÇóµØÃæÕ¾Ö§³Ö×Ô¶¨Òå PID ÃüÁî¡£
         * ÕâÀïÔÚ±£ÁôÔ­ÄäÃûÉÏÎ»»ú¹¦ÄÜÂë·¶Î§µÄ»ù´¡ÉÏ£¬
         * ·ÅÐÐ 0xF0(ÖØÖÃ PID) ºÍ 0xF1(±£´æ PID) Á½¸öÀ©Õ¹ÃüÁî£¬
         * ±ãÓÚ¾­ USB CDC -> Ò£¿ØÆ÷ -> NRF -> ·É¿Ø µÄÁ´Â·Í¸´«¡£
         */
        if( ((nrf2401_buf[2]>0)&&(nrf2401_buf[2]<=0x56))
            || (nrf2401_buf[2]==0xf0)
            || (nrf2401_buf[2]==0xf1) )
        {
          nrf2401_tx_flag=2;
        }
      }
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 15;
  RCC_OscInitStruct.PLL.PLLN = 144;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */
  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV8;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  /* [REQ-ADC] ±£³Ö 5 Â·É¨Ãè£º4 Â·Ò¡¸Ë + 1 Â·±¾»úµç³Ø¼ì²â¡£ */
  hadc1.Init.NbrOfConversion = 5;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_56CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = 4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = 5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 500000;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(NRF24L01_CSN_GPIO_Port, NRF24L01_CSN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LED1_Pin|NRF24L01_CE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED2_Pin */
  GPIO_InitStruct.Pin = LED2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : NRF24L01_CSN_Pin */
  GPIO_InitStruct.Pin = NRF24L01_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(NRF24L01_CSN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LED1_Pin NRF24L01_CE_Pin */
  GPIO_InitStruct.Pin = LED1_Pin|NRF24L01_CE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : NRF24L01_IRQ_Pin */
  GPIO_InitStruct.Pin = NRF24L01_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(NRF24L01_IRQ_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : KEY6_Pin KEY5_Pin KEY4_Pin KEY3_Pin
                           KEY9_Pin KEY8_Pin KEY7_Pin */
  GPIO_InitStruct.Pin = KEY6_Pin|KEY5_Pin|KEY4_Pin|KEY3_Pin
                          |KEY9_Pin|KEY8_Pin|KEY7_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : KEY10_Pin */
  GPIO_InitStruct.Pin = KEY10_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(KEY10_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */








