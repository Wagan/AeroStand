/**
  * @file    stepper.c
  * @brief   Драйвер шаговых двигателей (STEP/DIR/EN), 3 оси, полный шаг.
  */
#include "stepper.h"
#include "main.h"

#include <math.h>

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim9;

/* Тактовая частота таймеров, МГц (тактирование 168 МГц):
 * TIM3/TIM4 на APB1 = 84 МГц, TIM9 на APB2 = 168 МГц. */
#define TIM_CLK_APB1_MHZ    84UL
#define TIM_CLK_APB2_MHZ    168UL

/* Счётчики 16-битные. Два диапазона тика:
 *  freq >= 16 Гц: тик 1 МГц  (ARR = 1e6/f - 1 <= 62499; на 5 кГц ARR = 199)
 *  freq <  16 Гц: тик 10 кГц (ARR = 1e4/f - 1 <= 9999) */
#define TICK_FAST_HZ        1000000UL
#define TICK_SLOW_HZ        10000UL
#define FREQ_SLOW_BELOW     16UL

#define STEPS_MAX           0x7FFFFFFFUL

typedef struct {
  TIM_HandleTypeDef *htim;
  uint32_t           channel;
  uint32_t           active_channel;   /* HAL_TIM_ACTIVE_CHANNEL_x */
  uint32_t           cc_flag;          /* TIM_FLAG_CCx */
  uint32_t           tim_clk_mhz;
  GPIO_TypeDef      *dir_port;
  uint16_t           dir_pin;
  GPIO_TypeDef      *en_port;
  uint16_t           en_pin;
  GPIO_TypeDef      *step_port;
  uint16_t           step_pin;
  uint8_t            step_af;          /* GPIO_AFx_TIMy для возврата пина таймеру */
} axis_hw_t;

typedef struct {
  volatile uint32_t remaining;   /* осталось импульсов */
  volatile int32_t  pos;         /* позиция, шаги */
  volatile uint8_t  busy;
  volatile uint8_t  done;        /* флаг штатного завершения */
  volatile uint8_t  dir;
  volatile uint8_t  dir_valid;   /* было движение с момента включения */
  volatile uint8_t  notify;      /* по завершении выставлять done */
  volatile uint8_t  track;       /* слежение (JSET): цель target можно менять на лету */
  volatile int32_t  target;      /* цель слежения, шаги (абсолютная позиция) */
  volatile uint32_t freq;        /* Гц последнего движения */
  uint8_t           enabled;
  /* Калибровка (только RAM). */
  float             steps_per_deg;
  float             angle_min;
  float             angle_max;
  int32_t           zero_offset;   /* позиция нуля, шаги */
} axis_state_t;

static const axis_hw_t hw[STEPPER_AXES] = {
  { &htim3, TIM_CHANNEL_1, HAL_TIM_ACTIVE_CHANNEL_1, TIM_FLAG_CC1, TIM_CLK_APB1_MHZ,
    DIR0_GPIO_Port, DIR0_Pin, EN0_GPIO_Port, EN0_Pin, STEP0_GPIO_Port, STEP0_Pin, GPIO_AF2_TIM3 },
  { &htim4, TIM_CHANNEL_2, HAL_TIM_ACTIVE_CHANNEL_2, TIM_FLAG_CC2, TIM_CLK_APB1_MHZ,
    DIR1_GPIO_Port, DIR1_Pin, EN1_GPIO_Port, EN1_Pin, STEP1_GPIO_Port, STEP1_Pin, GPIO_AF2_TIM4 },
  { &htim9, TIM_CHANNEL_1, HAL_TIM_ACTIVE_CHANNEL_1, TIM_FLAG_CC1, TIM_CLK_APB2_MHZ,
    DIR2_GPIO_Port, DIR2_Pin, EN2_GPIO_Port, EN2_Pin, STEP2_GPIO_Port, STEP2_Pin, GPIO_AF3_TIM9 },
};

static axis_state_t st[STEPPER_AXES];

/* Слежение (JSET): частота как у сценария - max(500 Гц, отставание x 50), до 5 кГц. */
#define TRACK_FREQ_MIN_HZ    500UL
#define TRACK_CATCHUP_PER_S  50UL
#define LIVE_TIMEOUT_MS      1000UL     /* LIVE на экране, пока JSET приходят чаще */

static uint32_t live_tick;
static uint8_t  live_valid;

/* Режим пина STEP переключается только битами MODER (AFR остаётся с AF таймера,
 * его выставил HAL_TIM_MspPostInit). MODER общий для пинов порта (PB4 и PB7 -
 * один регистр), поэтому RMW под запретом прерываний: вызывается и из ISR. */
#define STEP_MODE_OUTPUT    1UL     /* GPIO Output, значение из ODR */
#define STEP_MODE_AF        2UL     /* выход таймера */

static void step_pin_mode(uint8_t axis, uint32_t mode)
{
  const axis_hw_t *h = &hw[axis];
  uint32_t sh = (uint32_t)__builtin_ctz(h->step_pin) * 2UL;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  h->step_port->MODER = (h->step_port->MODER & ~(3UL << sh)) | (mode << sh);
  __set_PRIMASK(primask);
}

/* STEP в простое: ODR=0 и режим Output -> пин активно держится в LOW. Выход
 * таймера с отключённым каналом такой гарантии не даёт (AF без CCxE), а
 * A4988 (в отличие от DRV8825) не имеет подтяжки на STEP и ловит наводки. */
static void step_pin_idle(uint8_t axis)
{
  HAL_GPIO_WritePin(hw[axis].step_port, hw[axis].step_pin, GPIO_PIN_RESET);
  step_pin_mode(axis, STEP_MODE_OUTPUT);
}

static void channel_stop(uint8_t axis)
{
  /* Выключает прерывание CC, выход канала и (если нет других каналов) счётчик,
   * сбрасывает CNT и CCR (CCR=0 - даже при случайном запуске выход LOW) и
   * отдаёт пин в GPIO Output LOW. Вызывается из ISR на спаде импульса. */
  (void)HAL_TIM_PWM_Stop_IT(hw[axis].htim, hw[axis].channel);
  __HAL_TIM_SET_COMPARE(hw[axis].htim, hw[axis].channel, 0U);
  __HAL_TIM_SET_COUNTER(hw[axis].htim, 0U);
  step_pin_idle(axis);
}

void stepper_init(void)
{
  for (uint8_t a = 0; a < STEPPER_AXES; a++) {
    channel_stop(a);
    HAL_GPIO_WritePin(hw[a].dir_port, hw[a].dir_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(hw[a].en_port, hw[a].en_pin, GPIO_PIN_SET);   /* выключен */
    st[a].remaining = 0;
    st[a].pos       = 0;
    st[a].busy      = 0;
    st[a].done      = 0;
    st[a].dir       = 0;
    st[a].dir_valid = 0;
    st[a].track     = 0;
    st[a].target    = 0;
    st[a].freq      = 0;
    st[a].enabled   = 0;
    st[a].steps_per_deg = 1.0f;
    st[a].angle_min     = -90.0f;
    st[a].angle_max     = 90.0f;
    st[a].zero_offset   = 0;
  }
}

stepper_status_t stepper_enable(uint8_t axis)
{
  if (axis >= STEPPER_AXES) {
    return STEPPER_ERR_AXIS;
  }
  HAL_GPIO_WritePin(hw[axis].en_port, hw[axis].en_pin, GPIO_PIN_RESET); /* активный LOW */
  st[axis].enabled = 1;
  return STEPPER_OK;
}

stepper_status_t stepper_disable(uint8_t axis)
{
  if (axis >= STEPPER_AXES) {
    return STEPPER_ERR_AXIS;
  }
  (void)stepper_stop(axis);
  HAL_GPIO_WritePin(hw[axis].en_port, hw[axis].en_pin, GPIO_PIN_SET);
  st[axis].enabled = 0;
  st[axis].dir_valid = 0;
  return STEPPER_OK;
}

static stepper_status_t move_impl(uint8_t axis, uint32_t steps, uint8_t dir, uint32_t freq_hz, uint8_t notify)
{
  if (axis >= STEPPER_AXES) {
    return STEPPER_ERR_AXIS;
  }
  if (steps == 0U || steps > STEPS_MAX) {
    return STEPPER_ERR_STEPS;
  }
  if (dir > 1U) {
    return STEPPER_ERR_DIR;
  }
  if (freq_hz < STEPPER_FREQ_MIN || freq_hz > STEPPER_FREQ_MAX) {
    return STEPPER_ERR_FREQ;
  }
  if (!st[axis].enabled) {
    return STEPPER_ERR_DISABLED;
  }
  if (st[axis].busy) {
    return STEPPER_ERR_BUSY;
  }

  const axis_hw_t *h = &hw[axis];
  TIM_HandleTypeDef *t = h->htim;

  /* Период в тиках выбранного диапазона. */
  uint32_t tick_hz = (freq_hz < FREQ_SLOW_BELOW) ? TICK_SLOW_HZ : TICK_FAST_HZ;
  uint32_t psc     = (h->tim_clk_mhz * 1000000UL) / tick_hz - 1UL;
  uint32_t period  = (tick_hz + freq_hz / 2UL) / freq_hz;     /* с округлением */
  uint32_t arr     = period - 1UL;
  uint32_t ccr     = period / 2UL;                            /* скважность ~50% */

  /* Направление до первого импульса (DRV8825: setup DIR >= 200 нс). */
  HAL_GPIO_WritePin(h->dir_port, h->dir_pin, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
  for (volatile uint32_t i = 0; i < 50U; i++) {
    __NOP();                                                  /* ~1 мкс @168 МГц */
  }

  st[axis].dir       = dir;
  st[axis].dir_valid = 1;
  st[axis].freq      = freq_hz;
  st[axis].remaining = steps;
  st[axis].done      = 0;
  st[axis].notify    = notify;
  st[axis].track     = 0;       /* слежение включает только stepper_set_target_angle */
  st[axis].busy      = 1;

  /* Канал выключен: безопасно менять PSC/ARR/CCR и сбросить счётчик (UG). */
  __HAL_TIM_SET_PRESCALER(t, psc);
  __HAL_TIM_SET_AUTORELOAD(t, arr);
  __HAL_TIM_SET_COMPARE(t, h->channel, ccr);
  __HAL_TIM_SET_COUNTER(t, 0U);
  (void)HAL_TIM_GenerateEvent(t, TIM_EVENTSOURCE_UPDATE);     /* загрузить PSC */
  __HAL_TIM_CLEAR_FLAG(t, TIM_FLAG_UPDATE | h->cc_flag);

  /* Пин - таймеру (канал ещё выключен, выход не двигается), затем старт:
   * выход сразу HIGH (CNT=0 < CCR), спад по совпадению с CCR = 1 шаг. */
  step_pin_mode(axis, STEP_MODE_AF);
  if (HAL_TIM_PWM_Start_IT(t, h->channel) != HAL_OK) {
    step_pin_idle(axis);
    st[axis].busy      = 0;
    st[axis].remaining = 0;
    return STEPPER_ERR_BUSY;
  }
  return STEPPER_OK;
}

stepper_status_t stepper_move(uint8_t axis, uint32_t steps, uint8_t dir, uint32_t freq_hz)
{
  return move_impl(axis, steps, dir, freq_hz, 1U);
}

uint8_t stepper_is_busy(uint8_t axis)
{
  return (axis < STEPPER_AXES) ? st[axis].busy : 0U;
}

stepper_status_t stepper_stop(uint8_t axis)
{
  if (axis >= STEPPER_AXES) {
    return STEPPER_ERR_AXIS;
  }
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (st[axis].busy) {
    channel_stop(axis);
    st[axis].remaining = 0;
    st[axis].busy      = 0;
    st[axis].track     = 0;
    st[axis].done      = 0;   /* аварийная остановка - не штатное завершение */
  }
  __set_PRIMASK(primask);
  return STEPPER_OK;
}

uint8_t stepper_is_enabled(uint8_t axis)
{
  return (axis < STEPPER_AXES) ? st[axis].enabled : 0U;
}

int32_t stepper_get_pos(uint8_t axis)
{
  return (axis < STEPPER_AXES) ? st[axis].pos : 0;
}

uint32_t stepper_get_freq(uint8_t axis)
{
  return (axis < STEPPER_AXES) ? st[axis].freq : 0U;
}

uint32_t stepper_get_remaining(uint8_t axis)
{
  return (axis < STEPPER_AXES) ? st[axis].remaining : 0U;
}

uint8_t stepper_get_dir(uint8_t axis)
{
  return (axis < STEPPER_AXES) ? st[axis].dir : 0U;
}

uint8_t stepper_has_dir(uint8_t axis)
{
  return (axis < STEPPER_AXES) ? st[axis].dir_valid : 0U;
}

uint8_t stepper_take_done(uint8_t axis)
{
  uint8_t d = 0;
  if (axis < STEPPER_AXES) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    d = st[axis].done;
    st[axis].done = 0;
    __set_PRIMASK(primask);
  }
  return d;
}

/* ---- Углы и калибровка ---------------------------------------------------- */

stepper_status_t stepper_set_calibration(uint8_t axis, float steps_per_degree)
{
  if (axis >= STEPPER_AXES) {
    return STEPPER_ERR_AXIS;
  }
  if (!isfinite(steps_per_degree) || steps_per_degree <= 0.0f) {
    return STEPPER_ERR_PARAM;
  }
  st[axis].steps_per_deg = steps_per_degree;
  return STEPPER_OK;
}

stepper_status_t stepper_set_limits(uint8_t axis, float min_deg, float max_deg)
{
  if (axis >= STEPPER_AXES) {
    return STEPPER_ERR_AXIS;
  }
  if (!isfinite(min_deg) || !isfinite(max_deg) || !(min_deg < max_deg)) {
    return STEPPER_ERR_PARAM;
  }
  st[axis].angle_min = min_deg;
  st[axis].angle_max = max_deg;
  return STEPPER_OK;
}

stepper_status_t stepper_set_zero(uint8_t axis)
{
  if (axis >= STEPPER_AXES) {
    return STEPPER_ERR_AXIS;
  }
  if (st[axis].busy) {
    return STEPPER_ERR_BUSY;
  }
  st[axis].zero_offset = st[axis].pos;
  return STEPPER_OK;
}

float stepper_get_angle(uint8_t axis)
{
  if (axis >= STEPPER_AXES) {
    return 0.0f;
  }
  return (float)(st[axis].pos - st[axis].zero_offset) / st[axis].steps_per_deg;
}

float stepper_get_calibration(uint8_t axis)
{
  return (axis < STEPPER_AXES) ? st[axis].steps_per_deg : 0.0f;
}

void stepper_get_limits(uint8_t axis, float *min_deg, float *max_deg)
{
  if (axis < STEPPER_AXES) {
    *min_deg = st[axis].angle_min;
    *max_deg = st[axis].angle_max;
  } else {
    *min_deg = 0.0f;
    *max_deg = 0.0f;
  }
}

static stepper_status_t angle_impl(uint8_t axis, float angle_deg, uint32_t freq_hz, uint8_t notify)
{
  if (axis >= STEPPER_AXES) {
    return STEPPER_ERR_AXIS;
  }
  if (freq_hz < STEPPER_FREQ_MIN || freq_hz > STEPPER_FREQ_MAX) {
    return STEPPER_ERR_FREQ;
  }
  if (!isfinite(angle_deg) || angle_deg < st[axis].angle_min || angle_deg > st[axis].angle_max) {
    return STEPPER_ERR_LIMIT;
  }
  if (!st[axis].enabled) {
    return STEPPER_ERR_DISABLED;
  }
  if (st[axis].busy) {
    return STEPPER_ERR_BUSY;
  }

  float target_f = angle_deg * st[axis].steps_per_deg;
  if (target_f > 1.0e9f || target_f < -1.0e9f) {
    return STEPPER_ERR_STEPS;
  }
  int32_t target = (int32_t)(target_f + (target_f >= 0.0f ? 0.5f : -0.5f)) + st[axis].zero_offset;
  int64_t delta  = (int64_t)target - (int64_t)st[axis].pos;

  if (delta == 0) {
    /* Уже в цели: импульсов нет, но завершение подтверждаем (OK + DONE). */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    st[axis].done = notify;
    __set_PRIMASK(primask);
    return STEPPER_OK;
  }
  uint64_t steps = (delta > 0) ? (uint64_t)delta : (uint64_t)(-delta);
  if (steps > STEPS_MAX) {
    return STEPPER_ERR_STEPS;
  }
  return move_impl(axis, (uint32_t)steps, (delta > 0) ? 1U : 0U, freq_hz, notify);
}

stepper_status_t stepper_move_to_angle(uint8_t axis, float angle_deg, uint32_t freq_hz)
{
  return angle_impl(axis, angle_deg, freq_hz, 1U);
}

stepper_status_t stepper_move_to_angle_quiet(uint8_t axis, float angle_deg, uint32_t freq_hz)
{
  return angle_impl(axis, angle_deg, freq_hz, 0U);
}

stepper_status_t stepper_set_target_angle(uint8_t axis, float angle_deg)
{
  if (axis >= STEPPER_AXES || !isfinite(angle_deg)) {
    return (axis >= STEPPER_AXES) ? STEPPER_ERR_AXIS : STEPPER_ERR_PARAM;
  }
  if (!st[axis].enabled) {
    return STEPPER_ERR_DISABLED;
  }
  /* Не ошибка, а зажим: джойстик не должен получать ERR LIMIT на краю хода. */
  if (angle_deg < st[axis].angle_min) { angle_deg = st[axis].angle_min; }
  if (angle_deg > st[axis].angle_max) { angle_deg = st[axis].angle_max; }

  float target_f = angle_deg * st[axis].steps_per_deg;
  if (target_f > 1.0e9f || target_f < -1.0e9f) {
    return STEPPER_ERR_STEPS;
  }
  int32_t target = (int32_t)(target_f + (target_f >= 0.0f ? 0.5f : -0.5f)) + st[axis].zero_offset;

  live_tick  = HAL_GetTick();
  live_valid = 1;

  stepper_status_t res = STEPPER_OK;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();                 /* ISR спада импульса не должна влезть посередине */
  if (st[axis].busy) {
    /* Движется: не останавливаем, просто новая цель. Направление и остаток
     * пересчитает ISR по спаду ближайшего импульса. */
    st[axis].target = target;
    st[axis].track  = 1;
  } else {
    int64_t delta = (int64_t)target - (int64_t)st[axis].pos;
    if (delta != 0) {
      uint64_t mag  = (delta > 0) ? (uint64_t)delta : (uint64_t)(-delta);
      uint32_t freq = (mag > 1000000ULL) ? STEPPER_FREQ_MAX : (uint32_t)(mag * TRACK_CATCHUP_PER_S);
      if (freq < TRACK_FREQ_MIN_HZ) { freq = TRACK_FREQ_MIN_HZ; }
      if (freq > STEPPER_FREQ_MAX)  { freq = STEPPER_FREQ_MAX; }
      res = move_impl(axis, (uint32_t)mag, (delta > 0) ? 1U : 0U, freq, 0U);
      if (res == STEPPER_OK) {
        st[axis].target = target;  /* до первого спада (>= полпериода) - мы ещё под __disable_irq */
        st[axis].track  = 1;
      }
    }
  }
  __set_PRIMASK(primask);
  return res;
}

uint8_t stepper_live_active(void)
{
  return (live_valid && (HAL_GetTick() - live_tick) < LIVE_TIMEOUT_MS) ? 1U : 0U;
}

int32_t stepper_steps_to_angle(uint8_t axis, float angle_deg)
{
  if (axis >= STEPPER_AXES || !isfinite(angle_deg)) {
    return 0;
  }
  float target_f = angle_deg * st[axis].steps_per_deg;
  if (target_f > 1.0e9f || target_f < -1.0e9f) {
    return 0;
  }
  int32_t target = (int32_t)(target_f + (target_f >= 0.0f ? 0.5f : -0.5f)) + st[axis].zero_offset;
  return target - st[axis].pos;
}

/* ---- Диагностика: ручные импульсы STEP через GPIO ------------------------ */

/* Установить пин и проверить, что на ножке (IDR) тот же уровень. */
static uint8_t pin_set_check(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState v)
{
  HAL_GPIO_WritePin(port, pin, v);
  for (volatile uint32_t i = 0; i < 20U; i++) {
    __NOP();                                  /* дать уровню установиться */
  }
  return (HAL_GPIO_ReadPin(port, pin) == v) ? 1U : 0U;
}

stepper_status_t stepper_pin_test(uint8_t axis, uint32_t pulses, uint8_t *fault)
{
  *fault = 0;
  if (axis >= STEPPER_AXES) {
    return STEPPER_ERR_AXIS;
  }
  if (pulses == 0U || pulses > STEPPER_PINTEST_MAX) {
    return STEPPER_ERR_STEPS;
  }
  if (st[axis].busy) {
    return STEPPER_ERR_BUSY;
  }

  const axis_hw_t *h = &hw[axis];
  GPIO_InitTypeDef g = {0};

  /* STEP: отобрать пин у таймера -> обычный выход, LOW. */
  HAL_GPIO_WritePin(h->step_port, h->step_pin, GPIO_PIN_RESET);
  g.Pin   = h->step_pin;
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(h->step_port, &g);

  /* DIR и EN: проверить, что ножки реально переключаются в обе стороны. */
  if (!pin_set_check(h->dir_port, h->dir_pin, GPIO_PIN_SET) ||
      !pin_set_check(h->dir_port, h->dir_pin, GPIO_PIN_RESET)) {
    *fault |= STEPPER_FAULT_DIR;
  }
  if (!pin_set_check(h->en_port, h->en_pin, GPIO_PIN_SET) ||
      !pin_set_check(h->en_port, h->en_pin, GPIO_PIN_RESET)) {   /* EN=LOW: включён */
    *fault |= STEPPER_FAULT_EN;
  }
  HAL_Delay(2);                               /* DRV8825: выход из сна до 1.7 мс */

  for (uint32_t i = 0; i < pulses; i++) {
    if (!pin_set_check(h->step_port, h->step_pin, GPIO_PIN_SET)) {
      *fault |= STEPPER_FAULT_STEP;
    }
    HAL_Delay(1);
    if (!pin_set_check(h->step_port, h->step_pin, GPIO_PIN_RESET)) {
      *fault |= STEPPER_FAULT_STEP;
    }
    HAL_Delay(1);
  }
  st[axis].pos      -= (int32_t)pulses;       /* DIR=0 -> позиция убывает */
  st[axis].dir       = 0;
  st[axis].dir_valid = 1;

  /* Вернуть AF (как в HAL_TIM_MspPostInit), EN - как было. */
  g.Mode      = GPIO_MODE_AF_PP;
  g.Alternate = h->step_af;
  HAL_GPIO_Init(h->step_port, &g);            /* заодно вернуть AFR для step_pin_mode() */
  step_pin_idle(axis);                        /* и сразу в простой: GPIO Output LOW */
  HAL_GPIO_WritePin(h->en_port, h->en_pin, st[axis].enabled ? GPIO_PIN_RESET : GPIO_PIN_SET);
  return STEPPER_OK;
}

/**
  * Прерывание Capture/Compare: спад STEP, т.е. импульс отработан.
  * Переопределяет weak-функцию HAL (вызывается из HAL_TIM_IRQHandler).
  */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
  for (uint8_t a = 0; a < STEPPER_AXES; a++) {
    if (hw[a].htim != htim || htim->Channel != hw[a].active_channel || !st[a].busy) {
      continue;
    }
    st[a].pos += st[a].dir ? 1 : -1;
    if (st[a].track) {
      /* Слежение: по спаду импульса сверяемся с актуальной целью. До следующего
       * фронта STEP >= полпериода (100 мкс на 5 кГц) - DIR успевает установиться. */
      int64_t delta = (int64_t)st[a].target - (int64_t)st[a].pos;
      if (delta == 0) {
        channel_stop(a);
        st[a].remaining = 0;
        st[a].busy      = 0;
        st[a].track     = 0;
        st[a].done      = st[a].notify;
      } else {
        uint8_t nd = (delta > 0) ? 1U : 0U;
        if (nd != st[a].dir) {
          HAL_GPIO_WritePin(hw[a].dir_port, hw[a].dir_pin, nd ? GPIO_PIN_SET : GPIO_PIN_RESET);
          st[a].dir = nd;
        }
        st[a].remaining = (uint32_t)((delta > 0) ? delta : -delta);
      }
      continue;
    }
    if (st[a].remaining > 0U) {
      st[a].remaining--;
    }
    if (st[a].remaining == 0U) {
      channel_stop(a);
      st[a].busy = 0;
      st[a].done = st[a].notify;
    }
  }
}
