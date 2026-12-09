#ifndef MAIN_H
#define MAIN_H
#include <stdint.h>
typedef struct { uint32_t PSC, ARR, RCR, SMCR, CR1, CNT; } TIM_TypeDef;
typedef struct { uint32_t unused; } GPIO_TypeDef;
typedef struct { TIM_TypeDef *Instance; uint32_t State; } TIM_HandleTypeDef;
typedef struct { uint32_t CFGR; } RCC_TypeDef;
extern TIM_TypeDef test_tim;
extern RCC_TypeDef test_rcc;
#define TIM1 (&test_tim)
#define RCC (&test_rcc)
#define RCC_CFGR_PPRE2 0x3800U
#define TIM_SMCR_SMS 7U
#define TIM_CR1_CMS 0x60U
#define TIM_CR1_DIR 0x10U
#define TIM_FLAG_UPDATE 1U
#define TIM1_UP_IRQn 25
#define HAL_TIM_STATE_READY 1U
#define HAL_OK 0
#define __HAL_TIM_SET_COUNTER(h,v) ((h)->Instance->CNT=(v))
#define __HAL_TIM_CLEAR_FLAG(h,v) ((void)(h),(void)(v))
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t v) { (void)v; }
uint32_t HAL_GetTick(void);
uint32_t HAL_RCC_GetPCLK2Freq(void);
void HAL_NVIC_ClearPendingIRQ(int irq);
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h);
#endif
