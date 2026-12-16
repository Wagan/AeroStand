/**
  * Хостовый тест разбора команды JSET (cmd_parser.c целиком, stepper/scenario - заглушки).
  *
  * Сборка и запуск (нужен gcc на ПК, не arm-none-eabi):
  *   gcc -std=c99 -Wall -Wextra -Itests/stubs -ICore/Inc -ICore/Src -o test_jset \
  *       tests/test_jset.c Core/Src/fmt.c -lm && ./test_jset
  */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "cmd_parser.c"          /* тестируем статические tx_buf/tx_head/tx_tail напрямую */

/* ---- заглушки ------------------------------------------------------------- */
USBD_HandleTypeDef hUsbDeviceHS;
uint8_t CDC_Transmit_HS(uint8_t *Buf, uint16_t Len) { (void)Buf; (void)Len; return USBD_OK; }

static uint8_t  g_enabled[STEPPER_AXES];
static uint8_t  g_scn_running;
static int      g_calls;
static uint8_t  g_call_axis[8];
static float    g_call_angle[8];

stepper_status_t stepper_set_target_angle(uint8_t a, float deg)
{
  g_call_axis[g_calls]  = a;
  g_call_angle[g_calls] = deg;
  g_calls++;
  return STEPPER_OK;
}
uint8_t stepper_is_enabled(uint8_t a) { return g_enabled[a]; }
uint8_t scenario_is_running(void)     { return g_scn_running; }

stepper_status_t stepper_enable(uint8_t a)  { (void)a; return STEPPER_OK; }
stepper_status_t stepper_disable(uint8_t a) { (void)a; return STEPPER_OK; }
stepper_status_t stepper_stop(uint8_t a)    { (void)a; return STEPPER_OK; }
stepper_status_t stepper_move(uint8_t a, uint32_t s, uint8_t d, uint32_t f) { (void)a;(void)s;(void)d;(void)f; return STEPPER_OK; }
stepper_status_t stepper_move_to_angle(uint8_t a, float g, uint32_t f) { (void)a;(void)g;(void)f; return STEPPER_OK; }
stepper_status_t stepper_pin_test(uint8_t a, uint32_t p, uint8_t *f) { (void)a;(void)p; *f = 0; return STEPPER_OK; }
stepper_status_t stepper_set_calibration(uint8_t a, float v) { (void)a;(void)v; return STEPPER_OK; }
stepper_status_t stepper_set_limits(uint8_t a, float l, float h) { (void)a;(void)l;(void)h; return STEPPER_OK; }
stepper_status_t stepper_set_zero(uint8_t a) { (void)a; return STEPPER_OK; }
uint8_t  stepper_is_busy(uint8_t a)   { (void)a; return 0; }
uint8_t  stepper_take_done(uint8_t a) { (void)a; return 0; }
int32_t  stepper_get_pos(uint8_t a)   { (void)a; return 0; }
float    stepper_get_angle(uint8_t a) { (void)a; return 0.0f; }
void     stepper_get_limits(uint8_t a, float *lo, float *hi) { (void)a; *lo = -90.0f; *hi = 90.0f; }

scenario_status_t scenario_add_keyframe(uint32_t t, float a, float b, float c) { (void)t;(void)a;(void)b;(void)c; return SCENARIO_OK; }
scenario_status_t scenario_clear(void) { return SCENARIO_OK; }
scenario_status_t scenario_start(void) { return SCENARIO_OK; }
void     scenario_stop(void) {}
uint32_t scenario_count(void)          { return 0; }
uint32_t scenario_get_time_ms(void)    { return 0; }
uint32_t scenario_get_elapsed_ms(void) { return 0; }
uint32_t scenario_get_total_ms(void)   { return 0; }
scenario_state_t scenario_get_state(void) { return SCENARIO_STATE_IDLE; }
uint8_t  scenario_get_abort_axis(void) { return 0; }
stepper_status_t scenario_get_abort_status(void) { return STEPPER_OK; }
uint8_t  scenario_get_error_axis(void) { return 0; }
float    scenario_get_error_angle(void){ return 0.0f; }
uint8_t  scenario_take_event(void)     { return 0; }

/* ---- проверки ------------------------------------------------------------- */
static int failures;

static void run(const char *line, const char *want_reply, int want_calls, const float *want_angles)
{
  char buf[CMD_LINE_MAX + 1U];
  char reply[128];
  size_t n = 0;

  cmd_init();
  g_calls = 0;
  (void)snprintf(buf, sizeof(buf), "%s", line);
  cmd_execute(buf);
  while (tx_tail != tx_head && n < sizeof(reply) - 1U) {
    reply[n++] = (char)tx_buf[tx_tail];
    tx_tail = (tx_tail + 1U) & (TX_SIZE - 1U);
  }
  reply[n] = '\0';

  int ok = (strcmp(reply, want_reply) == 0) && (g_calls == want_calls);
  for (int i = 0; ok && i < want_calls; i++) {
    ok = (g_call_axis[i] == (uint8_t)i) && fabsf(g_call_angle[i] - want_angles[i]) < 1e-4f;
  }
  printf("%s  \"%s\" -> %s", ok ? "PASS" : "FAIL", line, reply);
  if (!ok) {
    printf("      expected reply %s calls=%d, got calls=%d\n", want_reply, want_calls, g_calls);
    failures++;
  }
}

int main(void)
{
  memset(g_enabled, 1, sizeof(g_enabled));
  g_scn_running = 0;

  { const float a[] = { 10.0f, -5.0f, 0.0f };   run("JSET 10.0 -5.0 0.0", "OK\n", 3, a); }
  { const float a[] = { 15.0f, -15.0f, 14.9f }; run("JSET 20 -20 14.9",   "OK\n", 3, a); }  /* clamp +-15 */
  { const float a[] = { 1.5f, 0.0f, -0.25f };   run("jset 1.5 0 -0.25",   "OK\n", 3, a); }  /* регистр */
  run("JSET 1 2",       "ERR ARGS\n",  0, NULL);
  run("JSET 1 2 3 4",   "ERR ARGS\n",  0, NULL);
  run("JSET a b c",     "ERR VALUE\n", 0, NULL);
  run("JSET nan 0 0",   "ERR VALUE\n", 0, NULL);
  run("JSET inf 0 0",   "ERR VALUE\n", 0, NULL);

  g_enabled[1] = 0;                                        /* одна ось выключена: ни одна не двигается */
  run("JSET 1 2 3",     "ERR DISABLED\n", 0, NULL);
  g_enabled[1] = 1;

  g_scn_running = 1;                                       /* оси заняты сценарием */
  run("JSET 1 2 3",     "ERR BUSY\n", 0, NULL);
  g_scn_running = 0;

  printf(failures ? "\n%d FAILED\n" : "\nALL PASSED\n", failures);
  return failures ? 1 : 0;
}
