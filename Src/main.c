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
uint8_t edit_matrix = 1;     // Đang chỉnh kịch bản nào (1: Tiến, 2: Lùi...)
uint8_t edit_frame = 0;      // Đang chỉnh Frame số mấy (0 đến 7)
uint8_t edit_leg = 0;        // 0: Đang chỉnh Chân Phải, 1: Đang chỉnh Chân Trái
int tong_so_frame = 8;       // 8 dáng cho 1 chu kỳ là cực kỳ mượt
float toc_do_di = 4.0f;      // Tốc độ phát lại
// 1. KỊCH BẢN ĐI TIẾN (Forward) - Khởi tạo tạm 8 dáng trượt
float KichBan_Tien[8][4] = {
    { 70,  90, 110,  90}, { 70, 110, 110,  90},
    { 90, 110,  90,  90}, {110, 110,  70,  90},
    {110,  90,  70,  90}, {110,  90,  70, 110},
    { 90,  90,  90, 110}, { 70,  90, 110, 110}
};

// 2. KỊCH BẢN ĐI LÙI (Backward) - Đảo ngược của đi tiến
float KichBan_Lui[8][4] = {
    { 70,  90, 110,  90}, { 70,  90, 110, 110},
    { 90,  90,  90, 110}, {110,  90,  70, 110},
    {110,  90,  70,  90}, {110, 110,  70,  90},
    { 90, 110,  90,  90}, { 70, 110, 110,  90}
};

// 3. KỊCH BẢN RẼ TRÁI (Turn Left) - Chân trái lùi, Chân phải tiến
float KichBan_Trai[8][4] = {
    { 90,  90,  90,  90}, { 90, 110,  90,  90},
    {110, 110,  70,  90}, {110,  90,  70,  90},
    {110,  90,  70, 110}, { 90,  90,  90, 110},
    { 70,  90, 110, 110}, { 70,  90, 110,  90}
};

// 4. KỊCH BẢN RẼ PHẢI (Turn Right) - Chân phải lùi, Chân trái tiến
float KichBan_Phai[8][4] = {
    { 90,  90,  90,  90}, { 90,  90,  90, 110},
    { 70,  90, 110, 110}, { 70,  90, 110,  90},
    { 70, 110, 110,  90}, { 90, 110,  90,  90},
    {110, 110,  70,  90}, {110,  90,  70,  90}
};

// 5. KỊCH BẢN NHÚN NẢY TẠI CHỖ (Bật trọng tâm)
float KichBan_Nhay[8][4] = {
    { 90,  90,  90,  90}, { 90,  90,  90,  90}, // Đứng yên lấy đà
    { 90, 130,  90, 130}, { 90, 130,  90, 130}, // Hạ gập gối thật sâu
    { 90,  70,  90,  70}, { 90,  70,  90,  70}, // BẬT MẠNH: Duỗi thẳng gối
    { 90, 100,  90, 100}, { 90,  90,  90,  90}  // Tiếp đất giảm xóc
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
void Play_Keyframe(float matrix[][4]);
void Update_Servo_Editor(void);
float (*KichBan_HienTai)[4] = KichBan_Tien;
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
	  // Nếu không ở chế độ Nặn dáng (0) thì cứ vác Ma trận hiện tại ra phát lại
	        if (robot_state >= 1 && robot_state <= 5) {
	            Play_Keyframe(KichBan_HienTai);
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

// HÀM PHÁT LẠI KỊCH BẢN (PLAYBACK) - CÓ NỘI SUY SIÊU MƯỢT
// ==============================================================
void Play_Keyframe(float matrix[][4]) {
    static uint32_t thoi_gian_bat_dau = 0;
    static int frame_play = 0;

    uint32_t thoi_gian_chuyen = (uint32_t)(2000.0f / toc_do_di);
    int frame_tiep = frame_play + 1;
    if (frame_tiep >= tong_so_frame) frame_tiep = 0;

    uint32_t thoi_gian_da_qua = HAL_GetTick() - thoi_gian_bat_dau;

    if (thoi_gian_da_qua >= thoi_gian_chuyen) {
        frame_play = frame_tiep;
        thoi_gian_bat_dau = HAL_GetTick();
        thoi_gian_da_qua = 0;
        frame_tiep = frame_play + 1;
        if (frame_tiep >= tong_so_frame) frame_tiep = 0;
    }

    // Nội suy mượt mà giữa các Frame
    float progress = (float)thoi_gian_da_qua / (float)thoi_gian_chuyen;

    float d_p = matrix[frame_play][0] + (matrix[frame_tiep][0] - matrix[frame_play][0]) * progress;
    float g_p = matrix[frame_play][1] + (matrix[frame_tiep][1] - matrix[frame_play][1]) * progress;
    float d_t = matrix[frame_play][2] + (matrix[frame_tiep][2] - matrix[frame_play][2]) * progress;
    float g_t = matrix[frame_play][3] + (matrix[frame_tiep][3] - matrix[frame_play][3]) * progress;

    Servo_WriteAngle(&duiphai, d_p);
    Servo_WriteAngle(&goiphai, g_p);
    Servo_WriteAngle(&duitrai, d_t);
    Servo_WriteAngle(&goitrai, g_t);
}

// Hàm cập nhật Servo ngay lập tức khi đang trong chế độ Nặn Dáng
void Update_Servo_Editor(void) {
    Servo_WriteAngle(&duiphai, KichBan_HienTai[edit_frame][0]);
    Servo_WriteAngle(&goiphai, KichBan_HienTai[edit_frame][1]);
    Servo_WriteAngle(&duitrai, KichBan_HienTai[edit_frame][2]);
    Servo_WriteAngle(&goitrai, KichBan_HienTai[edit_frame][3]);
}

// ==============================================================
// NGẮT BLUETOOTH - STUDIO ĐIỀU KHIỂN & LẬP TRÌNH DÁNG
// ==============================================================
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        char bao_cao[80];

        // --- 1. CHỌN HÀNH ĐỘNG (PLAY) ---
        if (rx_data == '1')      { robot_state = 1; KichBan_HienTai = KichBan_Tien; sprintf(bao_cao, "PLAY: TIEN\r\n"); }
        else if (rx_data == '2') { robot_state = 2; KichBan_HienTai = KichBan_Lui;  sprintf(bao_cao, "PLAY: LUI\r\n"); }
        else if (rx_data == '3') { robot_state = 3; KichBan_HienTai = KichBan_Trai; sprintf(bao_cao, "PLAY: RE TRAI\r\n"); }
        else if (rx_data == '4') { robot_state = 4; KichBan_HienTai = KichBan_Phai; sprintf(bao_cao, "PLAY: RE PHAI\r\n"); }
        else if (rx_data == '5') { robot_state = 5; KichBan_HienTai = KichBan_Nhay; sprintf(bao_cao, "PLAY: NHUN NAY\r\n"); }

        // --- 2. VÀO CHẾ ĐỘ NẶN DÁNG (PAUSE) ---
        else if (rx_data == '0') {
            robot_state = 0;
            Update_Servo_Editor();
            sprintf(bao_cao, "EDIT MODE: Kich Ban %d - FRAME [%d]\r\n", edit_matrix, edit_frame);
        }

        // --- 3. ĐANG TRONG CHẾ ĐỘ EDIT (STATE = 0) THÌ MỚI ĐƯỢC BẤM CÁC NÚT DƯỚI ĐÂY ---
        else if (robot_state == 0) {

            // CHỌN FRAME ĐỂ NẶN
            if (rx_data == 'N') { // Next Frame
                edit_frame++; if (edit_frame >= tong_so_frame) edit_frame = 0;
                sprintf(bao_cao, "-> FRAME [%d]\r\n", edit_frame);
            }
            else if (rx_data == 'P') { // Prev Frame
                if (edit_frame == 0) edit_frame = tong_so_frame - 1; else edit_frame--;
                sprintf(bao_cao, "<- FRAME [%d]\r\n", edit_frame);
            }

            // CHỌN CHÂN ĐỂ NẶN
            else if (rx_data == 'A') { edit_leg = 0; sprintf(bao_cao, "CHON: CHAN PHAI\r\n"); }
            else if (rx_data == 'S') { edit_leg = 1; sprintf(bao_cao, "CHON: CHAN TRAI\r\n"); }

            // NẶN GÓC CHO CHÂN ĐÃ CHỌN (GHI THẲNG VÀO MA TRẬN)
            else if (rx_data == 'U') {
                if (edit_leg == 0) KichBan_HienTai[edit_frame][0] += 2.0f; // Đùi P
                else               KichBan_HienTai[edit_frame][2] += 2.0f; // Đùi T
                sprintf(bao_cao, "TANG DUI\r\n");
            }
            else if (rx_data == 'D') {
                if (edit_leg == 0) KichBan_HienTai[edit_frame][0] -= 2.0f;
                else               KichBan_HienTai[edit_frame][2] -= 2.0f;
                sprintf(bao_cao, "GIAM DUI\r\n");
            }
            else if (rx_data == 'L') {
                if (edit_leg == 0) KichBan_HienTai[edit_frame][1] -= 2.0f; // Gối P
                else               KichBan_HienTai[edit_frame][3] -= 2.0f; // Gối T
                sprintf(bao_cao, "THU GOI\r\n");
            }
            else if (rx_data == 'R') {
                if (edit_leg == 0) KichBan_HienTai[edit_frame][1] += 2.0f;
                else               KichBan_HienTai[edit_frame][3] += 2.0f;
                sprintf(bao_cao, "DUOI GOI\r\n");
            }

            // XUẤT CODE ĐỂ COPY LƯU LẠI
            else if (rx_data == 'F') {
                sprintf(bao_cao, "\r\n--- COPY DOAN NAY ---\r\n");
                HAL_UART_Transmit(&huart1, (uint8_t*)bao_cao, strlen(bao_cao), 50);

                for(int i=0; i<tong_so_frame; i++) {
                    sprintf(bao_cao, "{%.0f, %.0f, %.0f, %.0f},\r\n",
                        KichBan_HienTai[i][0], KichBan_HienTai[i][1], KichBan_HienTai[i][2], KichBan_HienTai[i][3]);
                    HAL_UART_Transmit(&huart1, (uint8_t*)bao_cao, strlen(bao_cao), 50);
                }
                sprintf(bao_cao, "---------------------\r\n");
            }

            // Ép Servo thay đổi ngay lập tức để nhìn bằng mắt
            if (rx_data == 'U' || rx_data == 'D' || rx_data == 'L' || rx_data == 'R' || rx_data == 'N' || rx_data == 'P') {
                Update_Servo_Editor();
            }
        }

        // Tốc độ phát (Tăng / Giảm) dùng chung cho mọi chế độ
        if (rx_data == 'T') { toc_do_di += 0.5f; sprintf(bao_cao, "SPEED: %.1f\r\n", toc_do_di); }
        if (rx_data == 'G') { toc_do_di -= 0.5f; if(toc_do_di < 0.5f) toc_do_di = 0.5f; sprintf(bao_cao, "SPEED: %.1f\r\n", toc_do_di); }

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
