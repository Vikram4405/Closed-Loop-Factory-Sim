/*
 * stm32f446re_baremetal_hil.c
 * ---------------------------------------------------------------------------
 * Bare-metal Hardware-in-the-Loop (HIL) PLC Sorter & Safety E-Stop Controller
 * Target : STMicroelectronics NUCLEO-F446RE (STM32F446RET6, Cortex-M4F)
 * Clock  : 16 MHz HSI (0 wait states, exact 115200 baud: BRR=139, 0.08% err)
 * Link   : USART2 (PA2 TX / PA3 RX) via ST-LINK/V2-1 USB Virtual COM Port
 *
 * Zero external libraries, zero heap allocation, exact port of
 * conveyor_sorter_controller.m using deterministic milli-unit fixed-point:
 *   MIN_CONFIDENCE_MILLI = 550   (0.550)
 *   NOMINAL_MOTOR_VOLTS  = 24.00 V
 *   DIVERTER_FORCE_N     = 45.00 N
 *   DIVERTER_HOLD_FRAMES = 9     (0.60 s @ 15 Hz)
 *   ESTOP_HOLD_FRAMES    = 20    (1.33 s @ 15 Hz)
 *   ESTOP_COOLDOWN_FRAME = 36    (~98 px FOV clearance)
 * ---------------------------------------------------------------------------
 */

#include <stdint.h>

/* ---- STM32F446RE Register Map (RM0390) ---- */
#define REG32(addr)        (*(volatile uint32_t *)(addr))

#define RCC_AHB1ENR        REG32(0x40023830UL)
#define RCC_APB1ENR        REG32(0x40023840UL)

#define GPIOA_MODER        REG32(0x40020000UL)
#define GPIOA_BSRR         REG32(0x40020018UL)
#define GPIOA_AFRL         REG32(0x40020020UL)

#define GPIOC_MODER        REG32(0x40020800UL)
#define GPIOC_IDR          REG32(0x40020810UL)

#define USART2_SR          REG32(0x40004400UL)
#define USART2_DR          REG32(0x40004404UL)
#define USART2_BRR         REG32(0x40004408UL)
#define USART2_CR1         REG32(0x4000440CUL)

#define DEMCR              REG32(0xE000EDFCUL)
#define DWT_CTRL           REG32(0xE0001000UL)
#define DWT_CYCCNT         REG32(0xE0001004UL)

/* ---- PLC Constants (matching conveyor_sorter_controller.m) ---- */
#define SYSCLK_HZ          16000000UL
#define MIN_CONF_MILLI     550
#define DIVERTER_HOLD_INIT 9
#define ESTOP_HOLD_INIT    20
#define ESTOP_COOLDOWN     36

/* ---- Linker symbols ---- */
extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

int main(void);

void Default_Handler(void) {
    while (1) {
    }
}

void Reset_Handler(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0U;
    }
    main();
    while (1) {
    }
}

/* Minimal vector table */
__attribute__((section(".isr_vector")))
const uint32_t vector_table[16] = {
    (uint32_t)&_estack,
    (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, /* NMI */
    (uint32_t)Default_Handler, /* HardFault */
    (uint32_t)Default_Handler, /* MemManage */
    (uint32_t)Default_Handler, /* BusFault */
    (uint32_t)Default_Handler, /* UsageFault */
    0, 0, 0, 0,
    (uint32_t)Default_Handler, /* SVCall */
    (uint32_t)Default_Handler, /* DebugMon */
    0,
    (uint32_t)Default_Handler, /* PendSV */
    (uint32_t)Default_Handler  /* SysTick */
};

/* ---- Hardware helpers ---- */
static void led_set(int on) {
    if (on) {
        GPIOA_BSRR = (1UL << 5);        /* PA5 HIGH (LD2 ON) */
    } else {
        GPIOA_BSRR = (1UL << (5 + 16)); /* PA5 LOW  (LD2 OFF) */
    }
}

static int button_pressed(void) {
    /* PC13 active LOW on NUCLEO-F446RE */
    return ((GPIOC_IDR & (1UL << 13)) == 0U);
}

static void uart_putc(char c) {
    while ((USART2_SR & (1UL << 7)) == 0U) { /* Wait TXE */
    }
    USART2_DR = (uint32_t)(uint8_t)c;
}

static void uart_puts(const char *s) {
    while (*s != '\0') {
        uart_putc(*s++);
    }
}

static void uart_put_u32(uint32_t val) {
    char buf[12];
    int i = 0;
    if (val == 0U) {
        uart_putc('0');
        return;
    }
    while (val > 0U) {
        buf[i++] = (char)('0' + (val % 10U));
        val /= 10U;
    }
    while (i > 0) {
        uart_putc(buf[--i]);
    }
}

static void uart_put_fixed3(uint32_t milli) {
    uint32_t whole = milli / 1000U;
    uint32_t frac  = milli % 1000U;
    uart_put_u32(whole);
    uart_putc('.');
    uart_putc((char)('0' + (frac / 100U)));
    uart_putc((char)('0' + ((frac / 10U) % 10U)));
    uart_putc((char)('0' + (frac % 10U)));
}

static int uart_try_getc(char *out) {
    if ((USART2_SR & (1UL << 5)) != 0U) { /* RXNE */
        *out = (char)(USART2_DR & 0xFFU);
        return 1;
    }
    return 0;
}

static int str_eq(const char *a, const char *b) {
    while (*a != '\0' && *b != '\0') {
        if (*a++ != *b++) {
            return 0;
        }
    }
    return (*a == '\0' && *b == '\0');
}

/* Parse decimal string as integer milli-units (e.g. "0.94" -> 940, "2" -> 2000) */
static const char *parse_milli(const char *p, int32_t *out) {
    int32_t neg = 0;
    int32_t whole = 0;
    int32_t frac = 0;
    int32_t scale = 100;

    while (*p == ' ' || *p == '\t') {
        p++;
    }
    if (*p == '-') {
        neg = 1;
        p++;
    }
    while (*p >= '0' && *p <= '9') {
        whole = whole * 10 + (*p - '0');
        p++;
    }
    if (*p == '.') {
        p++;
        while (*p >= '0' && *p <= '9') {
            if (scale > 0) {
                frac += (*p - '0') * scale;
                scale /= 10;
            }
            p++;
        }
    }
    *out = neg ? -(whole * 1000 + frac) : (whole * 1000 + frac);
    if (*p == ',') {
        p++;
    }
    return p;
}

/* ---- PLC Discrete State ---- */
typedef struct {
    int32_t diverter_hold_frames;
    int32_t estop_hold_frames;
    int32_t estop_cooldown_frames;
    int32_t estop_latched;
    int32_t prev_active_class;
    int32_t good_count;
    int32_t defect_count;
    int32_t estop_count;
} plc_state_t;

static plc_state_t g_plc;

static void plc_reset(void) {
    g_plc.diverter_hold_frames  = 0;
    g_plc.estop_hold_frames     = 0;
    g_plc.estop_cooldown_frames = 0;
    g_plc.estop_latched         = 0;
    g_plc.prev_active_class     = 0;
    g_plc.good_count            = 0;
    g_plc.defect_count          = 0;
    g_plc.estop_count           = 0;
    led_set(1);
}

static void plc_step(
    int32_t class_id,
    int32_t conf_milli,
    int32_t sc_defect_milli,
    int32_t sc_foreign_milli,
    int32_t sc_good_milli,
    int32_t auto_clear,
    int32_t *motor_v,
    int32_t *diverter_n,
    int32_t *estop_alarm) {

    /* Safety-first arbitration: foreign_object (2) > defect_part (1) > good_part (3) */
    int32_t eff_class = 0;
    if (sc_foreign_milli >= MIN_CONF_MILLI || (class_id == 2 && conf_milli >= MIN_CONF_MILLI)) {
        eff_class = 2;
    } else if (sc_defect_milli >= MIN_CONF_MILLI || (class_id == 1 && conf_milli >= MIN_CONF_MILLI)) {
        eff_class = 1;
    } else if (sc_good_milli >= MIN_CONF_MILLI || (class_id == 3 && conf_milli >= MIN_CONF_MILLI)) {
        eff_class = 3;
    }

    if (g_plc.estop_cooldown_frames > 0) {
        g_plc.estop_cooldown_frames--;
    }

    /* 1. Foreign Object Emergency Stop (Class 2) */
    if (eff_class == 2 && !g_plc.estop_latched && g_plc.estop_cooldown_frames == 0) {
        g_plc.estop_latched     = 1;
        g_plc.estop_hold_frames = ESTOP_HOLD_INIT;
        g_plc.estop_count++;
    }

    if (g_plc.estop_latched) {
        if (button_pressed()) {
            g_plc.estop_latched         = 0;
            g_plc.estop_hold_frames     = 0;
            g_plc.estop_cooldown_frames = ESTOP_COOLDOWN;
        } else if (auto_clear) {
            if (g_plc.estop_hold_frames > 0) {
                g_plc.estop_hold_frames--;
            } else {
                g_plc.estop_latched         = 0;
                g_plc.estop_cooldown_frames = ESTOP_COOLDOWN;
            }
        }
    }

    /* 2. Defective Part Pneumatic Diverter Arm #1 (Class 1) */
    if (!g_plc.estop_latched && eff_class == 1) {
        if (g_plc.prev_active_class != 1) {
            g_plc.defect_count++;
        }
        g_plc.diverter_hold_frames = DIVERTER_HOLD_INIT;
    } else if (g_plc.diverter_hold_frames > 0) {
        g_plc.diverter_hold_frames--;
    }

    /* 3. Good Machined Part Pass Counter (Class 3) */
    if (!g_plc.estop_latched && eff_class == 3 && g_plc.prev_active_class != 3) {
        g_plc.good_count++;
    }

    g_plc.prev_active_class = eff_class;

    /* Actuator commands + LD2 status LED */
    if (g_plc.estop_latched) {
        *motor_v     = 0;
        *diverter_n  = 0;
        *estop_alarm = 1;
        led_set(0);
    } else {
        *motor_v     = 24;
        *estop_alarm = 0;
        if (g_plc.diverter_hold_frames > 0) {
            *diverter_n = 45;
            led_set((g_plc.diverter_hold_frames & 1) != 0);
        } else {
            *diverter_n = 0;
            led_set(1);
        }
    }
}

static void handle_line(const char *line) {
    if (str_eq(line, "PING")) {
        uart_puts("PONG,NUCLEO-F446RE,16MHz_HSI_BAREMETAL\n");
        return;
    }
    if (str_eq(line, "RESET")) {
        plc_reset();
        uart_puts("OK,RESET\n");
        return;
    }

    int32_t vals[6] = {0, 0, 0, 0, 0, 0};
    const char *p = line;
    for (int i = 0; i < 6; i++) {
        p = parse_milli(p, &vals[i]);
    }

    int32_t class_id   = (vals[0] + (vals[0] >= 0 ? 500 : -500)) / 1000;
    int32_t conf_m     = vals[1];
    int32_t sc_def_m   = vals[2];
    int32_t sc_for_m   = vals[3];
    int32_t sc_good_m  = vals[4];
    int32_t auto_clear = (vals[5] >= 500) ? 1 : 0;

    int32_t motor_v = 0, diverter_n = 0, estop_alarm = 0;

    /* Cycle-accurate ARM Cortex-M4 DWT timing */
    uint32_t c0 = DWT_CYCCNT;
    plc_step(class_id, conf_m, sc_def_m, sc_for_m, sc_good_m, auto_clear,
             &motor_v, &diverter_n, &estop_alarm);
    uint32_t cycles = DWT_CYCCNT - c0;
    uint32_t exec_ns = (uint32_t)(((uint64_t)cycles * 1000ULL) / (SYSCLK_HZ / 1000000UL));

    uart_put_u32((uint32_t)motor_v);
    uart_puts(".00,");
    uart_put_u32((uint32_t)diverter_n);
    uart_puts(".00,");
    uart_put_u32((uint32_t)estop_alarm);
    uart_putc(',');
    uart_put_u32((uint32_t)g_plc.good_count);
    uart_putc(',');
    uart_put_u32((uint32_t)g_plc.defect_count);
    uart_putc(',');
    uart_put_u32((uint32_t)g_plc.estop_count);
    uart_putc(',');
    uart_put_fixed3(exec_ns); /* microseconds with 3 decimal places */
    uart_putc('\n');
}

int main(void) {
    /* Enable GPIOA, GPIOC, and USART2 clocks */
    RCC_AHB1ENR |= (1UL << 0) | (1UL << 2);
    RCC_APB1ENR |= (1UL << 17);

    /* Configure PA5 (LD2 green LED) as output */
    GPIOA_MODER &= ~(3UL << 10);
    GPIOA_MODER |=  (1UL << 10);

    /* Configure PC13 (B1 blue button) as input */
    GPIOC_MODER &= ~(3UL << 26);

    /* Configure PA2 (USART2_TX) & PA3 (USART2_RX) as Alternate Function 7 */
    GPIOA_MODER &= ~((3UL << 4) | (3UL << 6));
    GPIOA_MODER |=  ((2UL << 4) | (2UL << 6));
    GPIOA_AFRL  &= ~((0xFUL << 8) | (0xFUL << 12));
    GPIOA_AFRL  |=  ((7UL << 8) | (7UL << 12));

    /* Configure USART2: 16 MHz / 115200 = 138.89 -> BRR = 139 (0.08% error) */
    USART2_BRR = 139U;
    USART2_CR1 = (1UL << 13) | (1UL << 3) | (1UL << 2); /* UE | TE | RE */

    /* Enable ARM Cortex-M4 DWT cycle counter */
    DEMCR    |= (1UL << 24);
    DWT_CYCCNT = 0U;
    DWT_CTRL |= 1UL;

    plc_reset();

    char line_buf[128];
    uint8_t line_len = 0U;

    while (1) {
        char c;
        if (uart_try_getc(&c)) {
            if (c == '\r') {
                continue;
            }
            if (c == '\n') {
                line_buf[line_len] = '\0';
                if (line_len > 0U) {
                    handle_line(line_buf);
                }
                line_len = 0U;
            } else if (line_len < (sizeof(line_buf) - 1U)) {
                line_buf[line_len++] = c;
            }
        }
    }
}
