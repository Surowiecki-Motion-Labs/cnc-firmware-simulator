/*
 * Minimal fake STM32 HAL for the host-side firmware simulator.
 * Only the subset used by the simulator and CM4/CM7 modules is provided.
 */
#ifndef STM32H7XX_HAL_H
#define STM32H7XX_HAL_H

#include <stdint.h>

typedef struct { int id; } TIM_TypeDef;
typedef struct { int id; } GPIO_TypeDef;

typedef struct
{
    TIM_TypeDef *Instance;
} TIM_HandleTypeDef;

typedef struct
{
    uint32_t Pin;
    uint32_t Mode;
    uint32_t Pull;
    uint32_t Speed;
    uint32_t Alternate;
} GPIO_InitTypeDef;

typedef enum
{
    GPIO_PIN_RESET = 0,
    GPIO_PIN_SET = 1
} GPIO_PinState;

typedef enum
{
    HAL_OK = 0,
    HAL_ERROR = 1,
    HAL_BUSY = 2,
    HAL_TIMEOUT = 3
} HAL_StatusTypeDef;

#define GPIO_PIN_0   ((uint16_t)0x0001)
#define GPIO_PIN_1   ((uint16_t)0x0002)
#define GPIO_PIN_2   ((uint16_t)0x0004)
#define GPIO_PIN_3   ((uint16_t)0x0008)
#define GPIO_PIN_4   ((uint16_t)0x0010)
#define GPIO_PIN_5   ((uint16_t)0x0020)
#define GPIO_PIN_6   ((uint16_t)0x0040)
#define GPIO_PIN_7   ((uint16_t)0x0080)
#define GPIO_PIN_8   ((uint16_t)0x0100)
#define GPIO_PIN_9   ((uint16_t)0x0200)
#define GPIO_PIN_10  ((uint16_t)0x0400)
#define GPIO_PIN_11  ((uint16_t)0x0800)
#define GPIO_PIN_12  ((uint16_t)0x1000)
#define GPIO_PIN_13  ((uint16_t)0x2000)
#define GPIO_PIN_14  ((uint16_t)0x4000)
#define GPIO_PIN_15  ((uint16_t)0x8000)

extern GPIO_TypeDef sim_gpioa;
extern GPIO_TypeDef sim_gpioe;
#define GPIOA (&sim_gpioa)
#define GPIOE (&sim_gpioe)

#define GPIO_MODE_INPUT           0U
#define GPIO_MODE_OUTPUT_PP       1U
#define GPIO_MODE_AF_PP           2U
#define GPIO_NOPULL               0U
#define GPIO_PULLUP               1U
#define GPIO_PULLDOWN             2U
#define GPIO_SPEED_FREQ_LOW       0U
#define GPIO_SPEED_FREQ_VERY_HIGH 3U

void HAL_GPIO_Init(GPIO_TypeDef *GPIOx, GPIO_InitTypeDef *GPIO_Init);
void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
void HAL_Delay(uint32_t Delay);
uint32_t HAL_GetTick(void);
void HAL_IncTick(void);

extern TIM_TypeDef sim_tim1_instance;
extern TIM_TypeDef sim_tim2_instance;
extern TIM_TypeDef sim_tim3_instance;
#define TIM1 (&sim_tim1_instance)
#define TIM2 (&sim_tim2_instance)
#define TIM3 (&sim_tim3_instance)

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;

#define TIM_FLAG_UPDATE 0x0001U
#define TIM_CHANNEL_1   0x00000000U

HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *htim);
HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *htim);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t Channel);
void HAL_TIM_IRQHandler(TIM_HandleTypeDef *htim);

/* register access helpers normally expanded through CMSIS */
void sim_hal_set_autoreload(TIM_HandleTypeDef *htim, uint32_t value);
void sim_hal_set_counter(TIM_HandleTypeDef *htim, uint32_t value);
void sim_hal_clear_flag(TIM_HandleTypeDef *htim, uint32_t flag);
void sim_hal_set_compare(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t value);

#define __HAL_TIM_SET_AUTORELOAD(htim, val) sim_hal_set_autoreload((htim), (val))
#define __HAL_TIM_SET_COUNTER(htim, val)    sim_hal_set_counter((htim), (val))
#define __HAL_TIM_CLEAR_FLAG(htim, flag)    sim_hal_clear_flag((htim), (flag))
#define __HAL_TIM_SET_COMPARE(htim, ch, val) sim_hal_set_compare((htim), (ch), (val))
#define __NOP()                             ((void)0)

#endif /* STM32H7XX_HAL_H */
