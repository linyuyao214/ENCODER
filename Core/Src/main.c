/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "modbus_rtu.h"
#include "encoder.h"
#include "diag.h"
#include "usbd_def.h"
extern USBD_HandleTypeDef hUsbDeviceFS;
extern PCD_HandleTypeDef hpcd_USB_OTG_FS;
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 二分定位开关：1 = 只跑 USB（禁用全部应用代码），0 = 完整应用 */
#define USB_ONLY_TEST  0
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart4;
UART_HandleTypeDef huart5;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */
volatile uint32_t g_usb_evt_raw = 0U;   /* 诊断：GINTSTS 出现过的所有位（调试用） */
volatile uint32_t g_rxflvl_cnt = 0U;    /* 诊断：主循环观测到 RXFLVL 的次数 */
volatile uint32_t g_irq_cnt = 0U;       /* 诊断：OTG IRQ 进入次数（IRQ 死没死） */
volatile uint32_t g_epint_acc = 0U;     /* 诊断：IRQ 里见过的 EP0 IN/OUT 活动位 */

/* 运行时取证：CPU 侧读寄存器/内存，SWD 只读 RAM（SWD 直读 OTG 寄存器返回垃圾） */
volatile uint32_t g_otg_snap[20];       /* 每帧快照：见下方索引 */
volatile uint32_t g_snap_cnt = 0U;
/* g_otg_snap 索引: 0 GINTSTS, 1 GINTMSK, 2 GUSBCFG, 3 GCCFG, 4 PCGCCTL,
   5 GRXFSIZ, 6 DIEPTXF0, 7 DCFG, 8 DCTL, 9 DSTS, 10 DAINTMSK,
   11 DIEPCTL0, 12 DOEPCTL0, 13 GOTGCTL, 14 RCC->PLLCFGR, 15 RCC->CFGR,
   16 DAINT, 17 DOEPINT0, 18 DIEPINT0, 19 DOEPSIZ0 */

volatile uint32_t g_dsts_ring[32];      /* DSTS 1ms 环形历史（枚举速度/挂起状态） */
volatile uint32_t g_ring_wr = 0U;

volatile uint32_t g_init_log[16][8];    /* hpcd.Init 字段变化日志 */
volatile uint32_t g_init_log_n = 0U;
/* 每条: [0]=tick [1]=GINTSTS当时值 [2]=dev_endpoints [3]=speed [4]=dma
   [5]=ep0_mps [6]=phy_itface [7]=Sof_enable */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_UART4_Init(void);
static void MX_UART5_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USART6_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_UART4_Init();
  MX_UART5_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_USART6_UART_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  /* 初始化顺序：先修硬件（GPIO/全双工重配/DWT），再清槽位表，最后开 CDC */
#if !USB_ONLY_TEST
  MB_HwInit();
  ENC_Init();
  DIAG_Init();
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#if !USB_ONLY_TEST
    /* 诊断①：无条件捕获 GINTSTS 数据相关位（不受 pClassData 门控） */
    {
      uint32_t gintsts = USB_OTG_FS->GINTSTS;
      g_usb_evt_raw |= gintsts;
      if (gintsts & USB_OTG_GINTSTS_RXFLVL) { g_rxflvl_cnt++; }
    }

    /* 诊断②：hpcd.Init 字段变化日志（抓"谁改了 Init"）+ DSTS 环形历史 */
    {
      static uint32_t s_t_usbd = 0U;
      static uint32_t s_last[6] = {0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU,
                                   0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU};
      uint32_t now = HAL_GetTick();
      if (now != s_t_usbd)
      {
        s_t_usbd = now;
        const volatile uint32_t *init = (const volatile uint32_t *)
                                        (const void *)&hpcd_USB_OTG_FS.Init;
        uint32_t cur[6];
        for (uint32_t i = 0U; i < 6U; i++) { cur[i] = init[i]; }
        /* DSTS 环形历史 */
        g_dsts_ring[g_ring_wr++ & 31U] = ((USB_OTG_DeviceTypeDef *)
            ((uint32_t)USB_OTG_FS + USB_OTG_DEVICE_BASE))->DSTS;
        /* Init 变化检测 */
        for (uint32_t i = 0U; i < 6U; i++)
        {
          if (cur[i] != s_last[i])
          {
            if (g_init_log_n < 16U)
            {
              volatile uint32_t *rec = g_init_log[g_init_log_n];
              rec[0] = now;
              rec[1] = USB_OTG_FS->GINTSTS;
              for (uint32_t j = 0U; j < 6U; j++) { rec[2U + j] = cur[j]; }
              g_init_log_n++;
            }
            for (uint32_t j = 0U; j < 6U; j++) { s_last[j] = cur[j]; }
            break;
          }
        }
      }
    }

    /* 诊断③：每 10ms 寄存器快照（CPU 读，写进 RAM 供 SWD 取证） */
    {
      static uint32_t s_snap_t = 0U;
      if ((HAL_GetTick() - s_snap_t) >= 10U)
      {
        s_snap_t = HAL_GetTick();
        USB_OTG_DeviceTypeDef *dev = (USB_OTG_DeviceTypeDef *)
                                     ((uint32_t)USB_OTG_FS + USB_OTG_DEVICE_BASE);
        g_otg_snap[0]  = USB_OTG_FS->GINTSTS;
        g_otg_snap[1]  = USB_OTG_FS->GINTMSK;
        g_otg_snap[2]  = USB_OTG_FS->GUSBCFG;
        g_otg_snap[3]  = USB_OTG_FS->GCCFG;
        g_otg_snap[4]  = *(__IO uint32_t *)
                         ((uint32_t)USB_OTG_FS + USB_OTG_PCGCCTL_BASE);
        g_otg_snap[5]  = USB_OTG_FS->GRXFSIZ;
        g_otg_snap[6]  = USB_OTG_FS->DIEPTXF[0];
        g_otg_snap[7]  = dev->DCFG;
        g_otg_snap[8]  = dev->DCTL;
        g_otg_snap[9]  = dev->DSTS;
        g_otg_snap[10] = dev->DAINTMSK;
        g_otg_snap[11] = *(__IO uint32_t *)
                         ((uint32_t)USB_OTG_FS + 0x100U);  /* DIEPCTL0 */
        g_otg_snap[12] = *(__IO uint32_t *)
                         ((uint32_t)USB_OTG_FS + 0x300U);  /* DOEPCTL0 */
        g_otg_snap[13] = USB_OTG_FS->GOTGCTL;
        g_otg_snap[14] = RCC->PLLCFGR;
        g_otg_snap[15] = RCC->CFGR;
        g_otg_snap[16] = dev->DAINT;              /* 活动端点中断 */
        g_otg_snap[17] = *(__IO uint32_t *)
                         ((uint32_t)USB_OTG_FS + 0x308U);  /* DOEPINT0 */
        g_otg_snap[18] = *(__IO uint32_t *)
                         ((uint32_t)USB_OTG_FS + 0x108U);  /* DIEPINT0 */
        g_otg_snap[19] = *(__IO uint32_t *)
                         ((uint32_t)USB_OTG_FS + 0x304U);  /* DOEPSIZ0 */
        g_snap_cnt++;
      }
    }

    /* USB 重敲门：只要 Windows 还没配置成功（pClassData 为空），
       每 3.5s 主动断开 D+ 上拉 0.5s 再接回，直到主机完成枚举。
       用 DCTL.SDIS（规范的软断开），不用 PWRDWN（会连带关收发器）。 */
    if (hUsbDeviceFS.pClassData == NULL)
    {
      static uint32_t s_t_mark = 0U;
      static uint8_t  s_detached = 0U;
      uint32_t now = HAL_GetTick();
      USB_OTG_DeviceTypeDef *dev = (USB_OTG_DeviceTypeDef *)
                                   ((uint32_t)USB_OTG_FS + USB_OTG_DEVICE_BASE);

      if (!s_detached && (now - s_t_mark) >= 3000U)
      {
        dev->DCTL |= USB_OTG_DCTL_SDIS;             /* 断开 */
        s_detached = 1U;
      }
      else if (s_detached && (now - s_t_mark) >= 3500U)
      {
        dev->DCTL &= ~USB_OTG_DCTL_SDIS;            /* 接回 */
        s_detached = 0U;
        s_t_mark = now;
      }
      g_usb_evt_raw |= USB_OTG_FS->GINTSTS;         /* 诊断：捕获所有总线事件位 */
    }
#endif /* !USB_ONLY_TEST */

    /* 裸机三件套：命令处理（可能阻塞）-> 轮询（一次最多一个事务）-> 发送冲刷 */
#if !USB_ONLY_TEST
    DIAG_Poll();
    ENC_Poll();
    DIAG_FlushTx();
#endif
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_HalfDuplex_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * @brief UART5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART5_Init(void)
{

  /* USER CODE BEGIN UART5_Init 0 */

  /* USER CODE END UART5_Init 0 */

  /* USER CODE BEGIN UART5_Init 1 */

  /* USER CODE END UART5_Init 1 */
  huart5.Instance = UART5;
  huart5.Init.BaudRate = 115200;
  huart5.Init.WordLength = UART_WORDLENGTH_8B;
  huart5.Init.StopBits = UART_STOPBITS_1;
  huart5.Init.Parity = UART_PARITY_NONE;
  huart5.Init.Mode = UART_MODE_TX_RX;
  huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_HalfDuplex_Init(&huart5) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART5_Init 2 */

  /* USER CODE END UART5_Init 2 */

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
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_HalfDuplex_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_HalfDuplex_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_HalfDuplex_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, USART3_CRL_Pin|USART1_CRL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14|USART6_CRL_Pin|UART4_CRL_Pin|UART5_CRL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : USART3_CRL_Pin USART1_CRL_Pin */
  GPIO_InitStruct.Pin = USART3_CRL_Pin|USART1_CRL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PD14 USART6_CRL_Pin UART4_CRL_Pin UART5_CRL_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_14|USART6_CRL_Pin|UART4_CRL_Pin|UART5_CRL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : PB8 PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
#ifdef USE_FULL_ASSERT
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
