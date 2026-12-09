/* 模拟双路反馈，验证位置式PI、分段前馈、抗积分饱和及换向等待。 */
#include "motor.h"
#include "motor_port.h"
#include <assert.h>
#include <stdio.h>
TIM_TypeDef test_tim = {.PSC=71, .ARR=499};
RCC_TypeDef test_rcc;
TIM_HandleTypeDef htim1 = {&test_tim, HAL_TIM_STATE_READY};
static uint16_t counters[2];
static uint16_t duty[2];
static unsigned samples;
static Motor_Binding bindings[2] = {{.encoder_sign=1}, {.encoder_sign=1}};
uint32_t HAL_GetTick(void) { return samples / 2U; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 72000000U; }
void HAL_NVIC_ClearPendingIRQ(int irq) { (void)irq; }
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h) { (void)h; return HAL_OK; }
int MotorPort_Init(void) { return 0; }
uint16_t MotorPort_EncoderCount(uint8_t id) { return counters[id]; }
const Motor_Binding *MotorPort_Binding(uint8_t id) { return &bindings[id]; }
void MotorPort_SetDuty(uint8_t id, uint16_t value) { assert(value<=1000); duty[id]=value; }
void MotorPort_SetDirection(uint8_t id, uint8_t value) { (void)id; (void)value; }
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h);
static void step(int left, int right)
{
  counters[0] = (uint16_t)(counters[0]+left);
  counters[1] = (uint16_t)(counters[1]+right);
  samples++;
  HAL_TIM_PeriodElapsedCallback(&htim1);
}
static Motor_SpeedSample snapshot(Motor_Id id)
{
  Motor_SpeedSample s;
  assert(Motor_GetSpeedSample(id, &s)==MOTOR_OK);
  return s;
}
static void rest(void)
{
  Motor_StopAll();
  for (unsigned i=0;i<10;i++) { step(0,0); }
}
int main(void)
{
  assert(Motor_Init()==MOTOR_OK);
  assert(!snapshot(MOTOR_1).enabled && !snapshot(MOTOR_2).enabled);
  assert(Motor_SetSpeedGains(MOTOR_1,100000,0)==MOTOR_OK);
  assert(Motor_SetSpeedGains(MOTOR_2,100000,0)==MOTOR_OK);

  /* 左轮从手动输出切入P-only，等待结束后必须重新生成非零输出。 */
  assert(Motor_SetOutput(MOTOR_1,200)==MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_1,1000)==MOTOR_OK);
  step(0,0); step(0,0);
  assert(Motor_GetOutput(MOTOR_1)==0);
  step(0,0); step(0,0);
  assert(snapshot(MOTOR_1).enabled && snapshot(MOTOR_1).target_milli==1000);
  assert(Motor_GetOutput(MOTOR_1)==100 && !snapshot(MOTOR_2).enabled);
  for (unsigned i=0;i<4;i++) { step(1,0); }
  assert(snapshot(MOTOR_1).speed_milli==250);
  assert(Motor_GetOutput(MOTOR_1)==75 && duty[1]==0);

  /* 右轮也独立启用，不修改左轮目标；右轮反馈增加时其输出应下降。 */
  assert(Motor_SetSpeed(MOTOR_2,1500)==MOTOR_OK);
  step(1,0); step(1,0);
  assert(Motor_GetOutput(MOTOR_2)==150);
  for (unsigned i=0;i<4;i++) { step(1,4); }
  assert(snapshot(MOTOR_2).speed_milli==1000 && Motor_GetOutput(MOTOR_2)==50);
  assert(snapshot(MOTOR_1).target_milli==1000 && Motor_GetOutput(MOTOR_1)==75);

  /* 手动接管左轮仅关闭左轮PI，右轮继续闭环。 */
  assert(Motor_SetOutput(MOTOR_1,200)==MOTOR_OK);
  step(1,4); step(1,4);
  assert(!snapshot(MOTOR_1).enabled && snapshot(MOTOR_2).enabled);
  assert(Motor_GetOutput(MOTOR_1)==200);
  Motor_StopAll();
  for (unsigned i=0;i<8;i++) { step(0,0); }
  assert(!snapshot(MOTOR_1).enabled && !snapshot(MOTOR_2).enabled);
  assert(duty[0]==0 && duty[1]==0);

  /* 反向输出进入等待后，同样不能因为Ki=0失去比例作用。 */
  assert(Motor_SetSpeed(MOTOR_1,1000)==MOTOR_OK);
  step(0,0); step(0,0);
  assert(Motor_GetOutput(MOTOR_1)==100);
  assert(Motor_SetSpeed(MOTOR_1,-1000)==MOTOR_OK);
  for (unsigned i=0;i<4;i++) { step(0,0); }
  assert(Motor_GetOutput(MOTOR_1)==-100 && snapshot(MOTOR_1).enabled);
  Motor_StopAll();
  for (unsigned i=0;i<10;i++) { step(0,0); }
  /* 内部PWM换向暂停不能丢弃积分，运行中调参匹配实际输出。 */
  assert(Motor_SetSpeedGains(MOTOR_1,0,1000000)==MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_1,1000)==MOTOR_OK);
  for (unsigned i=0;i<40;i++) { step(0,0); }
  assert(Motor_GetOutput(MOTOR_1)==20);
  assert(Motor_SetSpeedGains(MOTOR_1,100000,1000000)==MOTOR_OK);
  for (unsigned i=0;i<6;i++) { step(8,0); }
  assert(Motor_GetOutput(MOTOR_1)<-150);
  rest();

  /* P项每周期直接取当前误差，不保留此前输出饱和造成的偏置。 */
  assert(Motor_SetSpeedGains(MOTOR_1,200000,0)==MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_1,-10000)==MOTOR_OK);
  for (unsigned i=0;i<6;i++) { step(0,0); }
  assert(Motor_GetOutput(MOTOR_1)==-1000);
  for (unsigned i=0;i<4;i++) { step(-32,0); }
  assert(snapshot(MOTOR_1).speed_milli==-8000);
  assert(Motor_GetOutput(MOTOR_1)==-400);
  rest();

  /* I-only饱和保持后，反向误差应立即消除积分，而非等待长时间解卷。 */
  assert(Motor_SetSpeedGains(MOTOR_1,0,100000000)==MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_1,1000)==MOTOR_OK);
  for (unsigned i=0;i<200;i++) { step(0,0); }
  assert(Motor_GetOutput(MOTOR_1)==1000);
  for (unsigned i=0;i<4;i++) { step(8,0); }
  assert(Motor_GetOutput(MOTOR_1)==900);
  rest();

  /* 总请求已被P+FF推至饱和时，不得悄悄积累I；反馈到位后仅剩FF。 */
  assert(Motor_SetSpeedGains(MOTOR_1,100000,1000000)==MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_1,20000)==MOTOR_OK);
  for (unsigned i=0;i<200;i++) { step(0,0); }
  assert(Motor_GetOutput(MOTOR_1)==1000);
  for (unsigned i=0;i<4;i++) { step(80,0); }
  assert(Motor_GetOutput(MOTOR_1)==477);
  rest();

  /* 单次积分越过FF剩余裕量时应抵达边界，不能整步丢弃导致I-only卡住。 */
  assert(Motor_SetSpeedGains(MOTOR_1,0,100000000)==MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_1,20000)==MOTOR_OK);
  step(0,0); step(0,0);
  assert(Motor_GetOutput(MOTOR_1)==1000);
  rest();

  /* 零增益隔离前馈，两路系数独立，恒定目标不会重复累加。 */
  assert(Motor_SetSpeedGains(MOTOR_1,0,0)==MOTOR_OK);
  assert(Motor_SetSpeedGains(MOTOR_2,0,0)==MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_1,20568)==MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_2,20568)==MOTOR_OK);
  for (unsigned i=0;i<40;i++) { step(0,0); }
  assert(Motor_GetOutput(MOTOR_1)==490 && Motor_GetOutput(MOTOR_2)==521);
  assert(snapshot(MOTOR_1).pwm_target==490);
  assert(Motor_SetSpeed(MOTOR_1,1714)==MOTOR_OK);
  step(0,0); step(0,0);
  assert(Motor_GetOutput(MOTOR_1)==0);
  assert(Motor_SetSpeed(MOTOR_1,2571)==MOTOR_OK);
  for (unsigned i=0;i<4;i++) { step(0,0); }
  assert(Motor_GetOutput(MOTOR_1)==44);
  assert(Motor_SetSpeed(MOTOR_1,3428)==MOTOR_OK);
  step(0,0); step(0,0);
  assert(Motor_GetOutput(MOTOR_1)==107);
  assert(Motor_SetSpeed(MOTOR_1,100000)==MOTOR_OK);
  step(0,0); step(0,0);
  assert(Motor_GetOutput(MOTOR_1)==1000);
  assert(Motor_SetSpeed(MOTOR_1,0)==MOTOR_OK);
  assert(Motor_GetOutput(MOTOR_1)==0 && !snapshot(MOTOR_1).enabled);
  rest();

  /* 反向未标定，不能将正向前馈取负后使用。 */
  assert(Motor_SetSpeed(MOTOR_1,-20568)==MOTOR_OK);
  for (unsigned i=0;i<8;i++) { step(0,0); }
  assert(Motor_GetOutput(MOTOR_1)==0);
  rest();

  /* 包含前馈时调参仍匹配当前输出，不能把前馈当作积分重复叠加。 */
  assert(Motor_SetSpeedGains(MOTOR_1,1000,0)==MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_1,20568)==MOTOR_OK);
  step(0,0); step(0,0);
  int16_t before = Motor_GetOutput(MOTOR_1);
  assert(before==510);
  assert(Motor_SetSpeedGains(MOTOR_1,2000,0)==MOTOR_OK);
  step(0,0); step(0,0);
  assert(Motor_GetOutput(MOTOR_1)==before);
  rest();
  /* 同一超速误差下按每轮配置增强制动，近目标仍使用基础比例。 */
  assert(Motor_SetSpeedGains(MOTOR_1,100000,0)==MOTOR_OK);
  assert(Motor_SetSpeedGains(MOTOR_2,100000,0)==MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_1,1000)==MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_2,1000)==MOTOR_OK);
  step(0,0); step(0,0);
  assert(Motor_GetOutput(MOTOR_1)==100 && Motor_GetOutput(MOTOR_2)==100);
  for (unsigned i=0;i<10;i++) { step(8,8); }
  assert(Motor_GetOutput(MOTOR_1)==-114 && Motor_GetOutput(MOTOR_2)==-107);
  rest();
  puts("PASS: positional PI, independent FF, blending, saturation, reverse and gain changes");
  return 0;
}
