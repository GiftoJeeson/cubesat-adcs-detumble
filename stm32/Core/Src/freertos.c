/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "adcs_app.h"
#include "adcs_link.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FRAME_PERIOD_MS   100U
#define RX_QUEUE_LENGTH   128U

/* Define ADCS_STRESS_DELAY_MS (for example 150) to make every 20th control frame run late.
 * Used only to show that the overrun and jitter counters work. */
#ifdef ADCS_STRESS_DELAY_MS
#define STRESS_EVERY_N_FRAMES 20U
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */


/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern UART_HandleTypeDef huart2;

static QueueHandle_t rx_queue;
static uint8_t       rx_byte;                 /* the byte the UART interrupt fills */
static volatile uint32_t rx_overflow_count;   /* bytes dropped because the queue was full */
static volatile uint32_t rx_error_count;      /* UART framing, noise or overrun errors */

/* Newest valid sensor sample, written by link_task, read by control_task. */
static adcs_sample_t latest_sample;
static bool          latest_valid;
/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void link_task(void *argument);
static void control_task(void *argument);
/* USER CODE END FunctionPrototypes */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

void MX_FREERTOS_Init(void)
{
  rx_queue = xQueueCreate(RX_QUEUE_LENGTH, sizeof(uint8_t));
  configASSERT(rx_queue != NULL);

  xTaskCreate(link_task, "link", 256, NULL, tskIDLE_PRIORITY + 3, NULL);
  xTaskCreate(control_task, "control", 384, NULL, tskIDLE_PRIORITY + 2, NULL);

  /* Start receiving one byte at a time. The callback below re-arms it. */
  (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
}

/* Runs in the USART2 interrupt: pass the byte to link_task and receive the next one. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  BaseType_t woken = pdFALSE;

  if (huart->Instance == USART2)
  {
    if (xQueueSendFromISR(rx_queue, &rx_byte, &woken) != pdTRUE)
    {
      rx_overflow_count++;
    }
    (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    portYIELD_FROM_ISR(woken);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    rx_error_count++;
    (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
  }
}

/* Takes bytes from the queue, finds frames, and keeps the newest sensor sample. */
static void link_task(void *argument)
{
  (void)argument;
  adcs_parser_t parser;
  adcs_frame_t frame;
  uint8_t byte;

  adcs_parser_init(&parser);

  for (;;)
  {
    if (xQueueReceive(rx_queue, &byte, portMAX_DELAY) == pdTRUE)
    {
      if ((adcs_parser_push(&parser, byte, &frame) == ADCS_PARSE_FRAME) &&
          (frame.type == ADCS_TYPE_SENSOR))
      {
        adcs_sample_t sample;

        if (adcs_decode_sensor(&frame, sample.b))
        {
          sample.seq = frame.seq;
          sample.rx_ms = (uint32_t)xTaskGetTickCount();   /* tick rate is 1000 Hz, 1 tick = 1 ms */
          taskENTER_CRITICAL();
          latest_sample = sample;
          latest_valid = true;
          taskEXIT_CRITICAL();
        }
      }
    }
  }
}

/* Runs once per 100 ms frame with xTaskDelayUntil, counts overruns and jitter (ADCS-06). */
static void control_task(void *argument)
{
  (void)argument;
  adcs_app_t app;
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t expected_ms = (uint32_t)last_wake;
#ifdef ADCS_STRESS_DELAY_MS
  uint32_t frame_count = 0U;
#endif

  adcs_app_init(&app);

  for (;;)
  {
    uint8_t out[ADCS_MAX_FRAME];
    adcs_sample_t sample;
    bool have;
    size_t length;
    /* This FreeRTOS (V10.3.1) has only the void vTaskDelayUntil, so check for an overrun
     * first: if the next wake time is already in the past, the call will not delay. */
    const TickType_t next_wake = last_wake + pdMS_TO_TICKS(FRAME_PERIOD_MS);
    const bool missed = ((int32_t)((uint32_t)xTaskGetTickCount() - (uint32_t)next_wake) > 0);
    uint32_t now_ms;

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(FRAME_PERIOD_MS));
    now_ms = (uint32_t)xTaskGetTickCount();

    expected_ms += FRAME_PERIOD_MS;
    adcs_app_record_cycle(&app, expected_ms, now_ms, missed);

    taskENTER_CRITICAL();
    sample = latest_sample;
    have = latest_valid;
    taskEXIT_CRITICAL();

    length = adcs_app_step(&app, have ? &sample : NULL, now_ms, out, sizeof out);
    if (length > 0U)
    {
      (void)HAL_UART_Transmit(&huart2, out, (uint16_t)length, HAL_MAX_DELAY);
    }

#ifdef ADCS_STRESS_DELAY_MS
    frame_count++;
    if ((frame_count % STRESS_EVERY_N_FRAMES) == 0U)
    {
      vTaskDelay(pdMS_TO_TICKS(ADCS_STRESS_DELAY_MS));
    }
#endif
  }
}

/* USER CODE END Application */
