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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "servo.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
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
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
Servo_t duiphai;
Servo_t goiphai;
Servo_t duitrai;
Servo_t goitrai;

uint8_t rx_data;
uint8_t robot_state = 0;  // 0: Đứng yên, 1: Đi Lê, 2: Đi Nảy, 3: Đi Keyframe

// BIẾN TINH CHỈNH
float goc_chuan = 90.0f;
float bu_tru_dui = 0.0f;
float bu_tru_goi = 0.0f;
float toc_do_di = 5.0f;
float amp_dui = 20.0f;
float amp_goi = 15.0f;

// === NÂNG CẤP KEYFRAME LÊN 20 DÁNG ===
int tong_so_frame = 4; // Hiện tại đang chạy 4 dáng. (Sẽ chỉnh được qua Bluetooth)

float KichBan_DiBo[20][4] = {
    // 4 dáng đầu tiên (Bạn đã dò)
    { 90, 110,  90, 110}, // Frame 0
    {110,  90,  90, 130}, // Frame 1
    {110, 110,  70, 110}, // Frame 2
    { 90, 130, 110,  90}, // Frame 3

    // 16 dáng dự phòng bên dưới (Điền số 90 chờ sẵn, sau này bạn ghi đè lên)
    {90,90,90,90}, {90,90,90,90}, {90,90,90,90}, {90,90,90,90},
    {90,90,90,90}, {90,90,90,90}, {90,90,90,90}, {90,90,90,90},
    {90,90,90,90}, {90,90,90,90}, {90,90,90,90}, {90,90,90,90},
    {90,90,90,90}, {90,90,90,90}, {90,90,90,90}, {90,90,90,90}
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
void Walk_Smooth(void);
void Walk_Dynamic_Bounce(void);
void Walk_Keyframe(void);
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
  MX_TIM2_Init();
  MX_I2C2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  Servo_Init(&duiphai, &htim2, TIM_CHANNEL_1, 90);
  Servo_Init(&goiphai, &htim2, TIM_CHANNEL_2, 90);
  Servo_Init(&duitrai, &htim2, TIM_CHANNEL_3, 90);
  Servo_Init(&goitrai, &htim2, TIM_CHANNEL_4, 90);
  HAL_UART_Receive_IT(&huart1, &rx_data, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  if (robot_state == 1)      Walk_Smooth();
	  else if (robot_state == 2) Walk_Dynamic_Bounce();
	  else if (robot_state == 3) Walk_Keyframe();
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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
  huart1.Init.BaudRate = 38400;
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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// ==========================================
// HÀM 1: ĐI LÊ ÊM ÁI
// ==========================================
void Walk_Smooth(void) {
    float t = (HAL_GetTick() / 1000.0f) * toc_do_di;

    // Góc trung tâm đã được xử lý bù ngược chân trái/phải
    float center_DP = goc_chuan + bu_tru_dui;
    float center_DT = goc_chuan - bu_tru_dui;
    float center_GP = goc_chuan + bu_tru_goi;
    float center_GT = goc_chuan - bu_tru_goi;

    // Sóng di chuyển
    float d_phai = center_DP + (amp_dui * sin(t));
    float d_trai = center_DT + (amp_dui * sin(t));
    float g_phai = center_GP + (amp_goi * cos(t));
    float g_trai = center_GT + (amp_goi * cos(t));

    Servo_WriteAngle(&duiphai, d_phai);
    Servo_WriteAngle(&goiphai, g_phai);
    Servo_WriteAngle(&duitrai, d_trai);
    Servo_WriteAngle(&goitrai, g_trai);
}

// ==========================================
// HÀM 2: ĐI NẢY QUÁN TÍNH
// ==========================================
void Walk_Dynamic_Bounce(void) {
    float t = (HAL_GetTick() / 1000.0f) * toc_do_di;

    float center_DP = goc_chuan + bu_tru_dui;
    float center_DT = goc_chuan - bu_tru_dui;
    float center_GP = goc_chuan + bu_tru_goi;
    float center_GT = goc_chuan - bu_tru_goi;

    float d_phai = center_DP + (amp_dui * sin(t));
    float d_trai = center_DT + (amp_dui * sin(t));

    float phase_shift = M_PI / 4.0f; // Lệch pha để đạp nảy
    float g_phai = center_GP + (amp_goi * sin(t + phase_shift));
    float g_trai = center_GT + (amp_goi * sin(t + phase_shift));

    Servo_WriteAngle(&duiphai, d_phai);
    Servo_WriteAngle(&goiphai, g_phai);
    Servo_WriteAngle(&duitrai, d_trai);
    Servo_WriteAngle(&goitrai, g_trai);
}

// ==========================================
// HÀM 3: ĐI BẰNG KEYFRAME
// ==========================================
void Walk_Keyframe(void) {
    static uint32_t thoi_gian_bat_dau = 0;
    static int frame_hien_tai = 0;

    // Tính thời gian cần thiết để đi từ Frame A sang Frame B (Dựa vào toc_do_di)
    // Tốc độ chậm (VD: toc_do_di = 2) -> Thời gian chuyển = 1000ms (1 giây cho 1 dáng)
    uint32_t thoi_gian_chuyen = (uint32_t)(2000.0f / toc_do_di);

    // Xác định Frame tiếp theo là Frame số mấy
    int frame_tiep_theo = frame_hien_tai + 1;
    if (frame_tiep_theo >= tong_so_frame) frame_tiep_theo = 0;

    // Tính xem đã trôi qua bao nhiêu mili-giây kể từ lúc bắt đầu Frame này
    uint32_t thoi_gian_da_qua = HAL_GetTick() - thoi_gian_bat_dau;

    // Nếu đã hết thời gian chuyển -> Chốt sổ, nhảy sang Frame tiếp theo
    if (thoi_gian_da_qua >= thoi_gian_chuyen) {
        frame_hien_tai = frame_tiep_theo;
        thoi_gian_bat_dau = HAL_GetTick(); // Reset đồng hồ
        thoi_gian_da_qua = 0;

        // Tính lại frame tiếp theo mới
        frame_tiep_theo = frame_hien_tai + 1;
        if (frame_tiep_theo >= tong_so_frame) frame_tiep_theo = 0;
    }

    // === MA THUẬT NỘI SUY TUYẾN TÍNH NẰM Ở ĐÂY ===
    // Tiến trình (progress) sẽ chạy từ 0.0 (mới bắt đầu) đến 1.0 (kết thúc frame)
    float progress = (float)thoi_gian_da_qua / (float)thoi_gian_chuyen;

    // Tự động băm nhỏ góc giữa 2 Frame
    float d_phai = KichBan_DiBo[frame_hien_tai][0] + (KichBan_DiBo[frame_tiep_theo][0] - KichBan_DiBo[frame_hien_tai][0]) * progress;
    float g_phai = KichBan_DiBo[frame_hien_tai][1] + (KichBan_DiBo[frame_tiep_theo][1] - KichBan_DiBo[frame_hien_tai][1]) * progress;
    float d_trai = KichBan_DiBo[frame_hien_tai][2] + (KichBan_DiBo[frame_tiep_theo][2] - KichBan_DiBo[frame_hien_tai][2]) * progress;
    float g_trai = KichBan_DiBo[frame_hien_tai][3] + (KichBan_DiBo[frame_tiep_theo][3] - KichBan_DiBo[frame_hien_tai][3]) * progress;

    Servo_WriteAngle(&duiphai, d_phai);
    Servo_WriteAngle(&goiphai, g_phai);
    Servo_WriteAngle(&duitrai, d_trai);
    Servo_WriteAngle(&goitrai, g_trai);
}

// ==========================================
// HÀM NGẮT BLUETOOTH (FULL ĐIỀU KHIỂN)
// ==========================================
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        char bao_cao[60];

        // --- ĐỔI CHẾ ĐỘ ---
        if (rx_data == '0') { robot_state = 0; sprintf(bao_cao, "MODE: DUNG YEN\r\n"); }
        else if (rx_data == '1') { robot_state = 1; sprintf(bao_cao, "MODE: SIN SMOOTH\r\n"); }
        else if (rx_data == '2') { robot_state = 2; sprintf(bao_cao, "MODE: SIN BOUNCE\r\n"); }
        else if (rx_data == '3') { robot_state = 3; sprintf(bao_cao, "MODE: KEYFRAME (%d DANG)\r\n", tong_so_frame); }

        // --- CHỈNH GÓC NGỒI XỔM ---
        else if (rx_data == 'U') { bu_tru_dui += 2.0f; sprintf(bao_cao, "DUI: %.0f\r\n", bu_tru_dui); }
        else if (rx_data == 'D') { bu_tru_dui -= 2.0f; sprintf(bao_cao, "DUI: %.0f\r\n", bu_tru_dui); }
        else if (rx_data == 'L') { bu_tru_goi -= 2.0f; sprintf(bao_cao, "GOI: %.0f\r\n", bu_tru_goi); }
        else if (rx_data == 'R') { bu_tru_goi += 2.0f; sprintf(bao_cao, "GOI: %.0f\r\n", bu_tru_goi); }

        // --- CHỈNH BIÊN ĐỘ VÀ TỐC ĐỘ ---
        else if (rx_data == 'I') { amp_dui += 2.0f; sprintf(bao_cao, "AMP DUI: %.0f\r\n", amp_dui); }
        else if (rx_data == 'K') { amp_dui -= 2.0f; sprintf(bao_cao, "AMP DUI: %.0f\r\n", amp_dui); }
        else if (rx_data == 'O') { amp_goi += 2.0f; sprintf(bao_cao, "AMP GOI: %.0f\r\n", amp_goi); }
        else if (rx_data == 'P') { amp_goi -= 2.0f; sprintf(bao_cao, "AMP GOI: %.0f\r\n", amp_goi); }
        else if (rx_data == 'T') { toc_do_di += 0.5f; sprintf(bao_cao, "TOC DO: %.1f\r\n", toc_do_di); }
        else if (rx_data == 'G') { toc_do_di -= 0.5f; if(toc_do_di < 0.5f) toc_do_di = 0.5f; sprintf(bao_cao, "TOC DO: %.1f\r\n", toc_do_di); }

        // --- NÚT Z VÀ X (TĂNG GIẢM SỐ LƯỢNG FRAME CẦN QUÉT) ---
        else if (rx_data == 'Z') {
            if (tong_so_frame < 20) tong_so_frame++;
            sprintf(bao_cao, "QUET: %d FRAME\r\n", tong_so_frame);
        }
        else if (rx_data == 'X') {
            if (tong_so_frame > 2) tong_so_frame--;
            sprintf(bao_cao, "QUET: %d FRAME\r\n", tong_so_frame);
        }

        // --- NÚT LẤY SỐ ---
        else if (rx_data == 'F') {
            sprintf(bao_cao, "{%.0f, %.0f, %.0f, %.0f},\r\n",
                duiphai.current_deg, goiphai.current_deg, duitrai.current_deg, goitrai.current_deg);
        }
        else {
            sprintf(bao_cao, "NHAN: %c\r\n", rx_data);
        }

        // Ép góc (Mode 0)
        if (robot_state == 0) {
            Servo_WriteAngle(&duiphai, goc_chuan + bu_tru_dui);
            Servo_WriteAngle(&goiphai, goc_chuan + bu_tru_goi);
            Servo_WriteAngle(&duitrai, goc_chuan - bu_tru_dui);
            Servo_WriteAngle(&goitrai, goc_chuan - bu_tru_goi);
        }

        HAL_UART_Transmit(&huart1, (uint8_t*)bao_cao, strlen(bao_cao), 50);
        HAL_UART_Receive_IT(&huart1, &rx_data, 1);
    }
}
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
