/*
 * nucleo_f446re_plc_hil.ino
 * ---------------------------------------------------------------------------
 * Hardware-in-the-Loop (HIL) Industrial PLC Sorter & Safety E-Stop Controller
 * Target : STMicroelectronics NUCLEO-F446RE (STM32F446RET6, Cortex-M4F @ 180 MHz)
 * Link   : ST-LINK/V2-1 USB Virtual COM Port @ 115200 baud (zero extra wires)
 *
 * Line-for-line C++ port of conveyor_sorter_controller.m:
 *   Class 0 = Empty Belt      -> 24.0 V motor,  0.0 N diverter
 *   Class 1 = defect_part     -> 24.0 V motor, 45.0 N diverter (9-frame hold = 0.60 s)
 *   Class 2 = foreign_object  ->  0.0 V E-Stop (20-frame hold + 36-frame cooldown)
 *   Class 3 = good_part       -> 24.0 V motor,  0.0 N diverter, increment GoodCount
 *
 * Safety-first arbitration priority:
 *   foreign_object (2) > defect_part (1) > good_part (3)
 *
 * Hardware I/O (built-in, no external wiring required):
 *   - LED_BUILTIN (PA5 / LD2) : Conveyor status (ON = running, OFF = E-Stop halt)
 *   - USER_BTN    (PC13 / B1) : Physical manual E-Stop acknowledge / clear button
 *   - DWT->CYCCNT             : Exact Cortex-M4F cycle-accurate latency (µs)
 *
 * Serial Protocol (ASCII, 115200 8N1, newline-terminated):
 *   CMD  : "PING\n"  -> "PONG,NUCLEO-F446RE,180MHz\n"
 *   CMD  : "RESET\n" -> "OK,RESET\n"
 *   STEP : "class_id,conf,sc_defect,sc_foreign,sc_good,auto_clear\n"
 *   RESP : "motor_v,diverter_n,estop_alarm,good_cnt,defect_cnt,estop_cnt,exec_us\n"
 * ---------------------------------------------------------------------------
 */

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Named PLC constants (matching conveyor_sorter_controller.m)
static const double   MIN_CONFIDENCE         = 0.55;
static const double   NOMINAL_MOTOR_VOLTS    = 24.0;
static const double   DIVERTER_FORCE_N       = 45.0;
static const int32_t  DIVERTER_HOLD_INIT     = 9;   // 0.60 s @ 15 Hz
static const int32_t  ESTOP_HOLD_INIT        = 20;  // 1.33 s @ 15 Hz
static const int32_t  ESTOP_COOLDOWN_INIT    = 36;  // ~98 px travel clearance
static const uint32_t SERIAL_BAUD            = 115200;

#ifndef LED_BUILTIN
#define LED_BUILTIN PA5
#endif
#ifndef USER_BTN
#define USER_BTN PC13
#endif

// PLC Discrete State
struct PlcState {
  int32_t diverter_hold_frames;
  int32_t estop_hold_frames;
  int32_t estop_cooldown_frames;
  bool    estop_latched;
  int32_t prev_active_class;
  int32_t good_count;
  int32_t defect_count;
  int32_t estop_count;
};

static PlcState g_plc;
static char     g_rx_buf[128];
static uint8_t  g_rx_len = 0;

static void dwt_init(void) {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void plc_reset(void) {
  g_plc.diverter_hold_frames  = 0;
  g_plc.estop_hold_frames     = 0;
  g_plc.estop_cooldown_frames = 0;
  g_plc.estop_latched         = false;
  g_plc.prev_active_class     = 0;
  g_plc.good_count            = 0;
  g_plc.defect_count          = 0;
  g_plc.estop_count           = 0;
  digitalWrite(LED_BUILTIN, HIGH);
}

static void plc_step(
    int32_t class_id,
    double  confidence,
    double  sc_defect,
    double  sc_foreign,
    double  sc_good,
    bool    auto_clear,
    double* motor_volts,
    double* diverter_force_n,
    double* estop_alarm) {

  // Safety-first priority arbitration: foreign (2) > defect (1) > good (3)
  int32_t eff_class = 0;
  if (sc_foreign >= MIN_CONFIDENCE || (class_id == 2 && confidence >= MIN_CONFIDENCE)) {
    eff_class = 2;
  } else if (sc_defect >= MIN_CONFIDENCE || (class_id == 1 && confidence >= MIN_CONFIDENCE)) {
    eff_class = 1;
  } else if (sc_good >= MIN_CONFIDENCE || (class_id == 3 && confidence >= MIN_CONFIDENCE)) {
    eff_class = 3;
  }

  // Decrement cooldown timer
  if (g_plc.estop_cooldown_frames > 0) {
    g_plc.estop_cooldown_frames--;
  }

  // 1. Foreign Object Emergency Stop (Class 2)
  if (eff_class == 2 && !g_plc.estop_latched && g_plc.estop_cooldown_frames == 0) {
    g_plc.estop_latched     = true;
    g_plc.estop_hold_frames = ESTOP_HOLD_INIT;
    g_plc.estop_count++;
  }

  // Physical blue user button (active LOW on NUCLEO-F446RE) clears latched E-Stop
  const bool btn_manual_clear = (digitalRead(USER_BTN) == LOW);

  if (g_plc.estop_latched) {
    if (btn_manual_clear) {
      g_plc.estop_latched         = false;
      g_plc.estop_hold_frames     = 0;
      g_plc.estop_cooldown_frames = ESTOP_COOLDOWN_INIT;
    } else if (auto_clear) {
      if (g_plc.estop_hold_frames > 0) {
        g_plc.estop_hold_frames--;
      } else {
        g_plc.estop_latched         = false;
        g_plc.estop_cooldown_frames = ESTOP_COOLDOWN_INIT;
      }
    }
  }

  // 2. Defective Part Pneumatic Diverter Arm #1 (Class 1)
  if (!g_plc.estop_latched && eff_class == 1) {
    if (g_plc.prev_active_class != 1) {
      g_plc.defect_count++;
    }
    g_plc.diverter_hold_frames = DIVERTER_HOLD_INIT;
  } else if (g_plc.diverter_hold_frames > 0) {
    g_plc.diverter_hold_frames--;
  }

  // 3. Good Machined Part Pass Counter (Class 3)
  if (!g_plc.estop_latched && eff_class == 3 && g_plc.prev_active_class != 3) {
    g_plc.good_count++;
  }

  g_plc.prev_active_class = eff_class;

  // Actuator outputs
  if (g_plc.estop_latched) {
    *motor_volts      = 0.0;
    *diverter_force_n = 0.0;
    *estop_alarm      = 1.0;
    digitalWrite(LED_BUILTIN, LOW);  // Halt indicator
  } else {
    *motor_volts = NOMINAL_MOTOR_VOLTS;
    *estop_alarm = 0.0;
    if (g_plc.diverter_hold_frames > 0) {
      *diverter_force_n = DIVERTER_FORCE_N;
      digitalWrite(LED_BUILTIN, ((g_plc.diverter_hold_frames & 1) != 0) ? HIGH : LOW);
    } else {
      *diverter_force_n = 0.0;
      digitalWrite(LED_BUILTIN, HIGH);  // Nominal run indicator
    }
  }
}

static void handle_line(char* line) {
  if (strcmp(line, "PING") == 0) {
    char out[64];
    snprintf(out, sizeof(out), "PONG,NUCLEO-F446RE,%luMHz\n", (unsigned long)(SystemCoreClock / 1000000UL));
    Serial.print(out);
    return;
  }
  if (strcmp(line, "RESET") == 0) {
    plc_reset();
    Serial.print("OK,RESET\n");
    return;
  }

  // Parse: class_id,conf,sc_defect,sc_foreign,sc_good,auto_clear
  double vals[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  int    idx = 0;
  char*  tok = strtok(line, ",");
  while (tok != NULL && idx < 6) {
    vals[idx++] = atof(tok);
    tok = strtok(NULL, ",");
  }
  if (idx < 6) {
    Serial.print("ERR,PARSE\n");
    return;
  }

  const int32_t class_id   = (int32_t)llround(vals[0]);
  const double  confidence = vals[1];
  const double  sc_defect  = vals[2];
  const double  sc_foreign = vals[3];
  const double  sc_good    = vals[4];
  const bool    auto_clear = (vals[5] >= 0.5);

  double motor_v    = 0.0;
  double diverter_n = 0.0;
  double estop      = 0.0;

  // Cycle-accurate timing of the real PLC control step
  const uint32_t cyc_start = DWT->CYCCNT;
  plc_step(class_id, confidence, sc_defect, sc_foreign, sc_good, auto_clear,
           &motor_v, &diverter_n, &estop);
  const uint32_t cyc_delta = DWT->CYCCNT - cyc_start;
  const double   exec_us   = (double)cyc_delta / ((double)SystemCoreClock / 1e6);

  char resp[128];
  snprintf(resp, sizeof(resp), "%.2f,%.2f,%.0f,%ld,%ld,%ld,%.3f\n",
           motor_v, diverter_n, estop,
           (long)g_plc.good_count, (long)g_plc.defect_count, (long)g_plc.estop_count,
           exec_us);
  Serial.print(resp);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(USER_BTN, INPUT_PULLUP);
  dwt_init();
  plc_reset();

  Serial.begin(SERIAL_BAUD);
  while (!Serial) {
    ;  // Wait for ST-LINK USB VCP
  }
}

void loop() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      g_rx_buf[g_rx_len] = '\0';
      if (g_rx_len > 0) {
        handle_line(g_rx_buf);
      }
      g_rx_len = 0;
    } else if (g_rx_len < (sizeof(g_rx_buf) - 1)) {
      g_rx_buf[g_rx_len++] = c;
    }
  }
}
