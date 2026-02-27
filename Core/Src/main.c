/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CMD_VEL_FEEDBACK 0x101
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define CAN_ID_MACRO_kaetekudasai 0x7FE // example CAN ID macro for testing
#define R 30.0//mm  //radious of wheel
#define CONV M_PI / 180.0f // 度/秒 を ラジアン/秒 に変換する時に掛ける
#define PPR 1000.0 //pulses per revolution
#define L_1 234.15 //[mm]
#define L_2 178.44 //[mm]
#define L_3 178.44 //[mm]
#define SIN_beta 80.7/178.44
#define COS_beta 159.15/178.44
#define PHI_1 M_PI/2 //[rad]
#define PHI_2 M_PI/3 //[rad]
#define PHI_3 M_PI*2/3 //[rad]
#define AVG_WINDOW_SIZE 25
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
FDCAN_HandleTypeDef hfdcan1;

SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim8;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
FDCAN_TxHeaderTypeDef TxHeader;
uint8_t whoami, whoami2, whoami3;
float gyro_x, gyro_y, gyro_z;
float accel_x, accel_y, accel_z;
float gyro_x1, gyro_y1, gyro_z1;
float gyro_x2, gyro_y2, gyro_z2;
float gyro_x3, gyro_y3, gyro_z3;
float accel_x1, accel_y1, accel_z1;
float accel_x2, accel_y2, accel_z2;
float accel_x3, accel_y3, accel_z3;
double gyro_x_bias = 0.0f;
double gyro_y_bias = 0.0f;
double gyro_z_bias = 0.0f;
const float G_sensitivity = 0.070f;
const float A_sensitivity = 0.488f;
float cos_30, sin_30;
int bias_set;
float beta = 0.1f; //Madgwickフィルタのゲイン
float roll, pitch, yaw;
float dt;
uint32_t last_time = 0;
uint8_t TxData[12] = {};

volatile double value1 = 0;
volatile double value2 = 0;
volatile double value3 = 0;
volatile double deg1 = 0.0f; //[rad]
volatile double deg2 = 0.0f; //[rad]
volatile double deg3 = 0.0f; //[rad]
volatile double x = 0.0f; //[cm]
volatile double y = 0.0f; //[cm]
volatile double w = 0.0f; //[rad]
volatile double dxl;
volatile double dyl;
volatile double dwl;

double cos_1 = 2;
double sin_1 = 2;
double cos_2 = 2;
double sin_2 = 2;
double cos_3 = 2;
double sin_3 = 2;

volatile double filtered_x;
volatile double filtered_y;
volatile double filtered_theta;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM8_Init(void);
static void MX_SPI2_Init(void);
/* USER CODE BEGIN PFP */
void interboard_comms_CAN_filter_init(FDCAN_FilterTypeDef *Hfdcan_Filter_Settings);
void interboard_comms_CAN_txheader_init(FDCAN_TxHeaderTypeDef *Htxheader);
HAL_StatusTypeDef interboard_comms_CAN_RxTxSettings_init(FDCAN_TxHeaderTypeDef *Htxheader);HAL_StatusTypeDef CAN_SEND(uint32_t CANID, uint32_t DataLength, uint8_t *txdata, FDCAN_HandleTypeDef *hfdcan, FDCAN_TxHeaderTypeDef *htxheader);
void u8_to_int(uint8_t *req, int32_t *des, uint32_t uint8_len);
void u8_to_float(uint8_t *req, float *des, uint32_t uint8_len);
void float_to_u8(float *req, uint8_t *des, uint32_t float_len);
void int_to_u8(int32_t *req, uint8_t *des, uint32_t int_len);

void LSM6_Write(uint8_t reg, uint8_t data, int port);
void LSM6_ReadMulti(uint8_t reg, uint8_t* pData, uint16_t size, int port);
uint8_t LSM6_Read(uint8_t reg, int port);
void INIT_IMU(int port);
float invSqrt(float x);
void MadgwickAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az, float dt);
void getEulerAngles();
void resetBias();
typedef struct {
    float buffer[AVG_WINDOW_SIZE]; // 静的に確保
    int index;
    int count;
    double sum;
} MovingAvgData;
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static MovingAvgData avg_x, avg_y, avg_theta;
int16_t read_encoder1_value(void)
{
  int32_t count_t = 0;
  uint32_t enc_buff = TIM2->CNT;
  TIM2->CNT = 0;
  if (enc_buff > 0x8fffffff)
  {
    count_t = (int32_t)enc_buff*-1;
  }
  else
  {
    count_t = (int32_t)enc_buff;
  }
  return (int16_t)count_t;
}

int16_t read_encoder2_value(void)
{
  int32_t count_t = 0;
  uint32_t enc_buff = TIM8->CNT;
  TIM8->CNT = 0;
  if (enc_buff > 0x8fffffff)
  {
    count_t = (int32_t)enc_buff*-1;
  }
  else
  {
    count_t = (int32_t)enc_buff;
  }
  return (int16_t)count_t;
}

int16_t read_encoder3_value(void)
{
  int32_t count_t = 0;
  uint32_t enc_buff = TIM1->CNT;
  TIM1->CNT = 0;
  if (enc_buff > 0x8fffffff)
  {
    count_t = (int32_t)enc_buff*-1;
  }
  else
  {
    count_t = (int32_t)enc_buff;
  }
  return (int16_t)count_t;
}

int _write(int file,char *ptr,int len)
{
  HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, 10);
  return len;
}

void init_averages(MovingAvgData *ma) {
    for(int i = 0; i < AVG_WINDOW_SIZE; i++) ma->buffer[i] = 0.0f;
    ma->index = 0;
    ma->count = 0;
    ma->sum = 0.0f;
}
float update_ma_isr(MovingAvgData *ma, float next_val) {
    // 古い値を引いて新しい値を足す (O(1)の計算)
    if (ma->count == AVG_WINDOW_SIZE) {
        ma->sum -= ma->buffer[ma->index];
    } else {
        ma->count++;
    }

    ma->buffer[ma->index] = next_val;
    ma->sum += next_val;
    ma->index = (ma->index + 1) % AVG_WINDOW_SIZE;

    return ma->sum / (float)ma->count;
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs){
	if (RESET != (RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE)) {

    /* Retrieve Rx messages from RX FIFO1 */
		uint8_t RxData[64] = {};
    FDCAN_RxHeaderTypeDef RxHeader;
		if (HAL_OK != HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO1, &RxHeader, RxData)) {
			printf("fdcan_getrxmessage is error\r\n");
			Error_Handler();
		}
    switch (RxHeader.Identifier)
    {
      case CAN_ID_MACRO_kaetekudasai: // change this value for testing. Reccommend to use an ID with privateDefined macro
        /* code */
        break;
      default:
        // printf("unknown CAN ID received: 0x%03lX\r\n", RxHeader.Identifier); // printf should be commented out within Callback
        break;
    }
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
	if (&htim6 == htim) { // 1000Hz
    if (bias_set == 1){ //IMUがONのとき
      whoami = LSM6_Read(0x0F,1);
      whoami2 = LSM6_Read(0x0F,2);
      whoami3 = LSM6_Read(0x0F,3);

      uint8_t buffer[12];
      LSM6_ReadMulti(0x22, buffer, 12, 1); // IMU1:一括読み出し
      gyro_x1 = ((int16_t)(buffer[1] << 8 | buffer[0]));
      gyro_y1 = ((int16_t)(buffer[3] << 8 | buffer[2]));
      gyro_z1 = ((int16_t)(buffer[5] << 8 | buffer[4]));
      accel_x1 = ((int16_t)(buffer[7] << 8 | buffer[6]));
      accel_y1 = ((int16_t)(buffer[9] << 8 | buffer[8]));
      accel_z1 = ((int16_t)(buffer[11] << 8 | buffer[10]));

      LSM6_ReadMulti(0x22, buffer, 12, 2); // IMU2:一括読み出し
      gyro_x2 = ((int16_t)(buffer[1] << 8 | buffer[0]));
      gyro_y2 = ((int16_t)(buffer[3] << 8 | buffer[2]));
      gyro_z2 = ((int16_t)(buffer[5] << 8 | buffer[4]));
      accel_x2 = ((int16_t)(buffer[7] << 8 | buffer[6]));
      accel_y2 = ((int16_t)(buffer[9] << 8 | buffer[8]));
      accel_z2 = ((int16_t)(buffer[11] << 8 | buffer[10]));

      LSM6_ReadMulti(0x22, buffer, 12, 3); // IMU3:一括読み出し
      gyro_x3 = ((int16_t)(buffer[1] << 8 | buffer[0]));
      gyro_y3 = ((int16_t)(buffer[3] << 8 | buffer[2]));
      gyro_z3 = ((int16_t)(buffer[5] << 8 | buffer[4]));
      accel_x3 = ((int16_t)(buffer[7] << 8 | buffer[6]));
      accel_y3 = ((int16_t)(buffer[9] << 8 | buffer[8]));
      accel_z3 = ((int16_t)(buffer[11] << 8 | buffer[10]));

      gyro_x = (float)(-gyro_y2 + gyro_y1*sin_30 - gyro_x1*cos_30 + gyro_x3*cos_30 + gyro_y3*sin_30)*G_sensitivity/3.0f - gyro_x_bias;
      gyro_y = (float)( gyro_x2 - gyro_y1*cos_30 - gyro_x1*sin_30 - gyro_x3*sin_30 + gyro_y3*cos_30)*G_sensitivity/3.0f - gyro_y_bias;
      gyro_z = (float)( gyro_z1 + gyro_z2 + gyro_z3 )*G_sensitivity/3.0f - gyro_z_bias;
      /*gyro_x = (float)(-gyro_y2) - gyro_x_bias;
      gyro_y = (float)( gyro_x2) - gyro_y_bias;
      gyro_z = (float)( gyro_z2) - gyro_z_bias;*/

      accel_x = (float)(-accel_y2 + accel_y1*sin_30 - accel_x1*cos_30 + accel_x3*cos_30 + accel_y3*sin_30)*A_sensitivity/3.0f;
      accel_y = (float)( accel_x2 - accel_y1*cos_30 - accel_x1*sin_30 - accel_x3*sin_30 + accel_y3*cos_30)*A_sensitivity/3.0f;
      accel_z = (float)( accel_z1 + accel_z2 + accel_z3 )*A_sensitivity/3.0f;
      /*accel_x = (float)(-accel_y2);//3.0f;
      accel_y = (float)( accel_x2);//3.0f;
      accel_z = (float)( accel_z2);//3.0f;*/

      if (fabs(gyro_x) < 0.5) gyro_x = 0.0;
      if (fabs(gyro_y) < 0.5) gyro_y = 0.0;
      if (fabs(gyro_z) < 0.5) gyro_z = 0.0;

      uint32_t now = HAL_GetTick();
      dt = (float)(now - last_time) * 0.001f; // 秒単位に変換
      last_time = now;
      if (dt <= 0) dt = 0.01f; // 0除算防止
      MadgwickAHRSupdateIMU(gyro_x, gyro_y, gyro_z, accel_x, accel_y, accel_z, dt);
      //getEulerAngles(); //デバッグ用
      //compensateGravity(accel_x, accel_y, accel_z);//重力補正

      float txdata_q[4] = {q[0], q[1], q[2], q[3]};
      uint8_t txdata_u8[12] = {0};

      float_to_u8(txdata_q, txdata_u8, 3);
    }

	  if (sin_3 != 2) { // 計測輪
      value1 = (float)read_encoder1_value();
      value2 = -(float)read_encoder2_value();
      value3 = (float)read_encoder3_value();
    
      deg1 = ((value1/PPR)*2*M_PI) / dt;
      deg2 = ((value2/PPR)*2*M_PI) / dt;
      deg3 = ((value3/PPR)*2*M_PI) / dt;

      dxl = ((-L_3*sin_3-L_2*sin_2)*deg1 + L_1*sin_1*(deg2 + deg3)) * R / (L_2*sin_2+L_3*sin_3) ;
      dyl = (-L_3*sin_3*deg2 + L_2*sin_2*deg3) * R / (L_2*sin_2+L_3*sin_3);
      dwl = -(deg2 + deg3) * R / (L_2*sin_2+L_3*sin_3);

      //x += dxl*cos(w + dwl/2) - dyl*sin(w + dwl/2);
      //y += dxl*sin(w + dwl/2) + dyl*cos(w + dwl/2);

      // 移動平均を計算（計算負荷は非常に低い）
      filtered_x = update_ma_isr(&avg_x, dxl)/1000.0; //mに変換 
      filtered_y = update_ma_isr(&avg_y, dyl)/1000.0; //mに変換
      filtered_theta = update_ma_isr(&avg_theta, dwl);

      x += (filtered_x * cos(w) - filtered_y * sin(w)) * dt;
      y += (filtered_x * sin(w) + filtered_y * cos(w)) * dt;
      w += filtered_theta * dt;

      float txdata_f[3] = {filtered_x, filtered_y, filtered_theta};
      uint8_t txdata_u8[12] = {0};
      float_to_u8(txdata_f, txdata_u8, 3);
      CAN_SEND(CMD_VEL_FEEDBACK, FDCAN_DLC_BYTES_12, txdata_u8, &hfdcan1, &TxHeader);
    }

    TxData[0] = (uint8_t) ( ((int16_t)filtered_x) >> 8);
    TxData[1] = (uint8_t) ( ((int16_t)filtered_x) & 0xff);
    TxData[2] = (uint8_t) ( ((int16_t)filtered_y) >> 8);
    TxData[3] = (uint8_t) ( ((int16_t)filtered_y) & 0xff);
    TxData[4] = (uint8_t) ( ((int16_t)filtered_theta) >> 8);
    TxData[5] = (uint8_t) ( ((int16_t)filtered_theta) & 0xff);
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
  setbuf(stdout, NULL);
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  cos_1 = cos(PHI_1);
  sin_1 = sin(PHI_1);
  cos_2 = SIN_beta;
  sin_2 = COS_beta;
  cos_3 = -SIN_beta;
  sin_3 = COS_beta;
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_FDCAN1_Init();
  MX_TIM6_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM8_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */
  init_averages(&avg_x);
  init_averages(&avg_y);
  init_averages(&avg_theta);
  if (HAL_OK != interboard_comms_CAN_RxTxSettings_init(&TxHeader)) Error_Handler();
  HAL_TIM_Base_Start_IT(&htim6);
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);

  INIT_IMU(1);
  INIT_IMU(2);
  INIT_IMU(3);
  cos_30 = sqrt(3)/2;
  sin_30 = 0.50f;
  // 起動時に1000回計測して平均をとる
  gyro_x_bias = 0.0f;
  gyro_y_bias = 0.0f;
  gyro_z_bias = 0.0f;
  bias_set = 0;
  for(int i=0; i<1000; i++) {
    uint8_t buffer6[6];
    LSM6_ReadMulti(0x22, buffer6, 6, 1); // IMU1:一括読み出し
    gyro_x1 = ((int16_t)(buffer6[1] << 8 | buffer6[0]));
    gyro_y1 = ((int16_t)(buffer6[3] << 8 | buffer6[2]));
    gyro_z1 = ((int16_t)(buffer6[5] << 8 | buffer6[4]));

    LSM6_ReadMulti(0x22, buffer6, 6, 2); // IMU2:一括読み出し
    gyro_x2 = ((int16_t)(buffer6[1] << 8 | buffer6[0]));
    gyro_y2 = ((int16_t)(buffer6[3] << 8 | buffer6[2]));
    gyro_z2 = ((int16_t)(buffer6[5] << 8 | buffer6[4]));

    LSM6_ReadMulti(0x22, buffer6, 6, 3); // IMU3:一括読み出し
    gyro_x3 = ((int16_t)(buffer6[1] << 8 | buffer6[0]));
    gyro_y3 = ((int16_t)(buffer6[3] << 8 | buffer6[2]));
    gyro_z3 = ((int16_t)(buffer6[5] << 8 | buffer6[4]));

    gyro_x_bias += (float)(-gyro_y2 + gyro_y1*sin_30 - gyro_x1*cos_30 + gyro_x3*cos_30 + gyro_y3*sin_30);
    gyro_y_bias += (float)( gyro_x2 - gyro_y1*cos_30 - gyro_x1*sin_30 - gyro_x3*sin_30 + gyro_y3*cos_30);
    gyro_z_bias += (float)( gyro_z1 + gyro_z2 + gyro_z3 );

    /*gyro_x_bias += (float)(-gyro_y2);
    gyro_y_bias += (float)( gyro_x2);
    gyro_z_bias += (float)( gyro_z2);*/

    HAL_Delay(1);
  }
  gyro_x_bias = gyro_x_bias *G_sensitivity * 0.001f / 3.0f;
  gyro_y_bias = gyro_y_bias *G_sensitivity * 0.001f / 3.0f;
  gyro_z_bias = gyro_z_bias *G_sensitivity * 0.001f / 3.0f;
  bias_set = 1;
  
  last_time = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /*who am i 読み取り*/
    //printf("test");

    /*value1 = read_encoder1_value();
    value2 = read_encoder2_value();
    value3 = read_encoder3_value();
    
    deg1 += ((value1/PPR)*2*M_PI);
    deg2 += ((value2/PPR)*2*M_PI);
    deg3 += ((value3/PPR)*2*M_PI);*/

    //printf("gyro_x:%d,gyro_y:%d,gyro_z:%d,\r\n",(int)gyro_x,(int)gyro_y,(int)gyro_z);
    //printf("accel_x:%d,accel_y:%d,accel_z:%d\r\n",(int)accel_x,(int)accel_y,(int)accel_z);
    //printf("1:%d,2:%d,3:%d\r\n",whoami,whoami2,whoami3);
    //printf("%.4f,%.4f,%.4f,%.4f\r\n", q[0], q[1], q[2], -q[3]);
    //printf("yaw:%.2f,pitch:%.2f,roll:%.2f\r\n",yaw,pitch,roll);
    /*printf(">");
    deg1 = ((value1/PPR)*2*M_PI);
    deg2 = ((value2/PPR)*2*M_PI);
    deg3 = ((value3/PPR)*2*M_PI);

    /*dxl = ((-L_3*sin_3-L_2*sin_2)*deg1 + L_1*sin_1*(deg2 + deg3)) * R / (L_2*sin_2+L_3*sin_3) ;
    dyl = (-L_3*sin_3*deg2 + L_2*sin_2*deg3) * R / (L_2*sin_2+L_3*sin_3);
    dwl = (deg2 + deg3) * R / (L_2*sin_2+L_3*sin_3);

    x += dxl*cos(w + dΘl/2) - dyl*sin(Θ + dΘl/2);
    y += dxl*sin(Θ + dΘl/2) + dyl*cos(Θ + dΘl/2);
    Θ += dΘl;

    printf(">");
    printf("value1:%d,",(int16_t)value1);
    printf("degree1:%d[mdeg],",(int16_t)deg1);
    printf("value2:%d,",(int16_t)value2);
    printf("degree2:%d[mdeg],",(int16_t)deg2);
    printf("value3:%d,",(int16_t)value3);
    printf("degree3:%d[mdeg],",(int16_t)deg3);
    printf("\r\n");*/

    /*デバッグ用*/
    //printf("1:%f,2:%f,3:%f\r\n",value1,value2, value3);
    printf("x:%f,y:%f,w:%f\r\n",x,y,w);
    //printf("v1:%f,v2:%f,v3:%f,d1:%f,d2:%f,d3:%f\r\n",dxl,dyl,dwl,filtered_x,filtered_y,filtered_theta);
    HAL_Delay(10);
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_FD_BRS;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 4;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 15;
  hfdcan1.Init.NominalTimeSeg2 = 4;
  hfdcan1.Init.DataPrescaler = 2;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 15;
  hfdcan1.Init.DataTimeSeg2 = 4;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 79;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim8, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */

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
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, IMU3_CS_Pin|IMU2_CS_Pin|IMU1_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Board_LED_GPIO_Port, Board_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : PB0 PB1 PB4 PB8
                           PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_4|GPIO_PIN_8
                          |GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : IMU3_CS_Pin IMU2_CS_Pin IMU1_CS_Pin */
  GPIO_InitStruct.Pin = IMU3_CS_Pin|IMU2_CS_Pin|IMU1_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : Board_LED_Pin */
  GPIO_InitStruct.Pin = Board_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Board_LED_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void interboard_comms_CAN_filter_init(FDCAN_FilterTypeDef *Hfdcan_Filter_Settings)
{
  Hfdcan_Filter_Settings->IdType = FDCAN_STANDARD_ID;
  Hfdcan_Filter_Settings->FilterIndex = 0;
  Hfdcan_Filter_Settings->FilterType = FDCAN_FILTER_RANGE;
  Hfdcan_Filter_Settings->FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  Hfdcan_Filter_Settings->FilterID1 = 0x00;
  Hfdcan_Filter_Settings->FilterID2 = 0x7ff;
}

void interboard_comms_CAN_txheader_init(FDCAN_TxHeaderTypeDef *Htxheader)
{
  Htxheader->Identifier = 0x00;
  Htxheader->IdType = FDCAN_STANDARD_ID;
  Htxheader->TxFrameType = FDCAN_DATA_FRAME;
  Htxheader->DataLength = FDCAN_DLC_BYTES_8;
  Htxheader->ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  Htxheader->FDFormat = FDCAN_FD_CAN;
  Htxheader->BitRateSwitch = FDCAN_BRS_ON;
  Htxheader->TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  Htxheader->MessageMarker = 0;
}

HAL_StatusTypeDef interboard_comms_CAN_RxTxSettings_init(FDCAN_TxHeaderTypeDef *Htxheader)
{
  FDCAN_FilterTypeDef FDCAN_Filter_settings;
  interboard_comms_CAN_filter_init(&FDCAN_Filter_settings);
  interboard_comms_CAN_txheader_init(Htxheader);
  if (HAL_OK != HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN_Filter_settings))
  {
    printf("fdcan_configfilter is error\r\n");
    return HAL_ERROR;
  }
  if (HAL_OK != HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_FILTER_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE))
  {
    printf("fdcan_configglobalfilter is error\r\n");
    return HAL_ERROR;
  }
  if (HAL_OK != HAL_FDCAN_Start(&hfdcan1))
  {
    printf("fdcan_start is error\r\n");
    return HAL_ERROR;
  }
  if (HAL_OK != HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0))
  {
    printf("fdcan_activatenotification is error\r\n");
    return HAL_ERROR;
  }

  return HAL_OK;
}

// CAN_SEND(0x7FE, TxData, &hfdcan1, &TxHeader); // example usage
HAL_StatusTypeDef CAN_SEND(uint32_t CANID, uint32_t DataLength, uint8_t *txdata, FDCAN_HandleTypeDef *hfdcan, FDCAN_TxHeaderTypeDef *htxheader)
{
  htxheader->DataLength = DataLength;
  htxheader->Identifier = CANID;
  if (HAL_OK != HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, htxheader, txdata))
  {
    printf("addmessage error\r\n");
    return HAL_ERROR;
  }
  return HAL_OK;
}

void LSM6_Write(uint8_t reg, uint8_t data, int port)
{
    GPIO_TypeDef* PORT;
    uint16_t PIN;
    uint8_t tx[2];
    tx[0] = reg & 0x7F;   // Write（MSB=0）
    tx[1] = data;

    if(port == 1) { PORT = IMU1_CS_GPIO_Port; PIN = IMU1_CS_Pin; }
    else if(port == 2) { PORT = IMU2_CS_GPIO_Port; PIN = IMU2_CS_Pin; }
    else { PORT = IMU3_CS_GPIO_Port; PIN = IMU3_CS_Pin; }

    HAL_GPIO_WritePin(PORT, PIN, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi2, tx, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(PORT, PIN, GPIO_PIN_SET);
}

uint8_t LSM6_Read(uint8_t reg, int port) { //1つのIMUから単独で読み出す場合
    GPIO_TypeDef* PORT;
    uint16_t PIN;
    uint8_t tx = reg | 0x80;  // Read（MSB=1）
    uint8_t rx = 0;

    if(port == 1) { PORT = IMU1_CS_GPIO_Port; PIN = IMU1_CS_Pin; }
    else if(port == 2) { PORT = IMU2_CS_GPIO_Port; PIN = IMU2_CS_Pin; }
    else { PORT = IMU3_CS_GPIO_Port; PIN = IMU3_CS_Pin; }

    HAL_GPIO_WritePin(PORT, PIN, GPIO_PIN_RESET); // CS LOW
    HAL_SPI_Transmit(&hspi2, &tx, 1, HAL_MAX_DELAY); // アドレス送信
    HAL_SPI_Receive(&hspi2, &rx, 1, HAL_MAX_DELAY); // データ受信
    HAL_GPIO_WritePin(PORT, PIN, GPIO_PIN_SET); // CS HIGH

    return rx;
}

void LSM6_ReadMulti(uint8_t reg, uint8_t* pData, uint16_t size, int port) { //1つのIMUからまとめて読み出す場合
    GPIO_TypeDef* PORT;
    uint16_t PIN;
    //uint8_t tx = reg | 0x80;

    if(port == 1) { PORT = IMU1_CS_GPIO_Port; PIN = IMU1_CS_Pin; }
    else if(port == 2) { PORT = IMU2_CS_GPIO_Port; PIN = IMU2_CS_Pin; }
    else { PORT = IMU3_CS_GPIO_Port; PIN = IMU3_CS_Pin; }

    /*HAL_GPIO_WritePin(PORT, PIN, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi2, &tx, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi2, pData, size, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(PORT, PIN, GPIO_PIN_SET);*/

    uint8_t tx_buf[13] = {0};
    uint8_t rx_buf[13] = {0};
    tx_buf[0] = reg | 0x80;

    HAL_GPIO_WritePin(PORT, PIN, GPIO_PIN_RESET);
    // 送信と受信を同時に行う（サイズは アドレス1byte + データ分）
    if(HAL_SPI_TransmitReceive(&hspi2, tx_buf, rx_buf, size + 1, HAL_MAX_DELAY) == HAL_OK) {
        // rx_buf[0]はアドレス送信時のゴミなので、rx_buf[1]からコピー
        for(int i = 0; i < size; i++) {
            pData[i] = rx_buf[i + 1];
        }
    }
    HAL_GPIO_WritePin(PORT, PIN, GPIO_PIN_SET);
}

void INIT_IMU(int port){
  /*センサの初期化*/
  LSM6_Write(0x12, 0x44,port); // CTRL3: reboot,BDU有効化,アドレス自動インクリメント有効化
  /*ジャイロの初期化*/
  LSM6_Write(0x15, 0x04,port); // CTRL6: FS=±2000dps
  LSM6_Write(0x11, 0x06,port); // CTRL2: ODR=120Hz
  /*加速度の初期化*/
  LSM6_Write(0x17, 0x03,port); // CTRL8: FS=±16g
  LSM6_Write(0x10, 0x06,port); // CTRL1: ODR=120Hz
}

float invSqrt(float x){
  return 1.0f / sqrtf(x);
}

void MadgwickAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az, float dt){
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;
  float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2, _8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

  // 度/秒 を ラジアン/秒 に変換
  gx *= CONV;
  gy *= CONV;
  gz *= CONV;

  // ジャイロによるクォータニオンの変化率
  qDot1 = 0.5f * (-q[1] * gx - q[2] * gy - q[3] * gz);
  qDot2 = 0.5f * (q[0] * gx + q[2] * gz - q[3] * gy);
  qDot3 = 0.5f * (q[0] * gy - q[1] * gz + q[3] * gx);
  qDot4 = 0.5f * (q[0] * gz + q[1] * gy - q[2] * gx);

  // 加速度が有効な場合のみ補正計算を行う
  if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
    recipNorm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

    // 勾配降下法の計算
    _2q0 = 2.0f * q[0]; _2q1 = 2.0f * q[1]; _2q2 = 2.0f * q[2]; _2q3 = 2.0f * q[3];
    _4q0 = 4.0f * q[0]; _4q1 = 4.0f * q[1]; _4q2 = 4.0f * q[2];
    _8q1 = 8.0f * q[1]; _8q2 = 8.0f * q[2];
    q0q0 = q[0] * q[0]; q1q1 = q[1] * q[1]; q2q2 = q[2] * q[2]; q3q3 = q[3] * q[3];

    s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q[1] - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    s2 = 4.0f * q0q0 * q[2] + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    s3 = 4.0f * q1q1 * q[3] - _2q1 * ax + 4.0f * q2q2 * q[3] - _2q2 * ay;

    recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    s0 *= recipNorm; s1 *= recipNorm; s2 *= recipNorm; s3 *= recipNorm;

    qDot1 -= beta * s0; qDot2 -= beta * s1; qDot3 -= beta * s2; qDot4 -= beta * s3;
  }

  // 積分してクォータニオンを更新
  q[0] += qDot1 * dt; q[1] += qDot2 * dt; q[2] += qDot3 * dt; q[3] += qDot4 * dt;
  recipNorm = invSqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  q[0] *= recipNorm; q[1] *= recipNorm; q[2] *= recipNorm; q[3] *= recipNorm;
}

void getEulerAngles(){
  roll  = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])) * 57.29578f;
  pitch = asinf(2.0f * (q[0] * q[2] - q[3] * q[1])) * 57.29578f;
  yaw   = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3])) * 57.29578f;
}

void resetBias(){
  // 起動時に1000回計測して平均をとる
  gyro_x_bias = 0.0f;
  gyro_y_bias = 0.0f;
  gyro_z_bias = 0.0f;
  bias_set = 0;
  for(int i=0; i<1000; i++) {
    uint8_t buffer6[6];
    LSM6_ReadMulti(0x22, buffer6, 6, 1); // IMU1:一括読み出し
    gyro_x1 = ((int16_t)(buffer6[1] << 8 | buffer6[0]));
    gyro_y1 = ((int16_t)(buffer6[3] << 8 | buffer6[2]));
    gyro_z1 = ((int16_t)(buffer6[5] << 8 | buffer6[4]));

    LSM6_ReadMulti(0x22, buffer6, 6, 2); // IMU2:一括読み出し
    gyro_x2 = ((int16_t)(buffer6[1] << 8 | buffer6[0]));
    gyro_y2 = ((int16_t)(buffer6[3] << 8 | buffer6[2]));
    gyro_z2 = ((int16_t)(buffer6[5] << 8 | buffer6[4]));

    LSM6_ReadMulti(0x22, buffer6, 6, 3); // IMU3:一括読み出し
    gyro_x3 = ((int16_t)(buffer6[1] << 8 | buffer6[0]));
    gyro_y3 = ((int16_t)(buffer6[3] << 8 | buffer6[2]));
    gyro_z3 = ((int16_t)(buffer6[5] << 8 | buffer6[4]));

    gyro_x_bias += (float)(-gyro_y2 + gyro_y1*sin_30 - gyro_x1*cos_30 + gyro_x3*cos_30 + gyro_y3*sin_30);
    gyro_y_bias += (float)( gyro_x2 - gyro_y1*cos_30 - gyro_x1*sin_30 - gyro_x3*sin_30 + gyro_y3*cos_30);
    gyro_z_bias += (float)( gyro_z1 + gyro_z2 + gyro_z3 );

    /*gyro_x_bias += (float)(-gyro_y2);
    gyro_y_bias += (float)( gyro_x2);
    gyro_z_bias += (float)( gyro_z2);*/

    HAL_Delay(1);
  }
  gyro_x_bias = gyro_x_bias *G_sensitivity * 0.001f / 3.0f;
  gyro_y_bias = gyro_y_bias *G_sensitivity * 0.001f / 3.0f;
  gyro_z_bias = gyro_z_bias *G_sensitivity * 0.001f / 3.0f;
  bias_set = 1;
  
  last_time = HAL_GetTick();
}

void u8_to_float(uint8_t *req, float *des, uint32_t uint8_len)
{
  union IntAndFloat {
    uint32_t ival;
    float fval;
  };
  for(int i = 0; i < uint8_len/4; i++){
    uint32_t f32_u32 = ((req[i*4] << 24) | (req[i*4+1] << 16) | (req[i*4+2] << 8) | (req[i*4+3]));
    union IntAndFloat target;
    target.ival = f32_u32;
    des[i] = target.fval;
  }
}

void u8_to_int(uint8_t *req, int32_t *des, uint32_t uint8_len)
{
  for(int i = 0; i < uint8_len/4; i++){
    uint32_t u32 = ((req[i*4] << 24) | (req[i*4+1] << 16) | (req[i*4+2] << 8) | (req[i*4+3]));
    des[i] = (int32_t)u32;
  }
}

void float_to_u8(float *req, uint8_t *des, uint32_t float_len)
{
  union IntAndFloat {
    uint32_t ival;
    float fval;
  };
  for (int i = 0; i < float_len; i++)
  {
    union IntAndFloat target;
    target.fval = req[i];
    uint32_t val = target.ival;
    des[i*4    ] = (uint8_t)((val >> 24) & 0xff);
    des[i*4 + 1] = (uint8_t)((val >> 16) & 0xff);
    des[i*4 + 2] = (uint8_t)((val >>  8) & 0xff);
    des[i*4 + 3] = (uint8_t)((val      ) & 0xff);
  }
}

void int_to_u8(int32_t *req, uint8_t *des, uint32_t int_len)
{
  for (int i = 0; i < int_len; i++)
  {
    uint32_t val = (uint32_t)req[i];
    des[i*4    ] = (uint8_t)((val >> 24) & 0xff);
    des[i*4 + 1] = (uint8_t)((val >> 16) & 0xff);
    des[i*4 + 2] = (uint8_t)((val >>  8) & 0xff);
    des[i*4 + 3] = (uint8_t)((val      ) & 0xff);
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
