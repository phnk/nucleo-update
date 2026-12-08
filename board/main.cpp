#include <cstdint>

#include "config.h"
#include "api.h"
#include "degraded.h"

#define REG(addr) (*reinterpret_cast<volatile std::uint32_t*>(addr))
#define RCC_AHB1ENR REG(0x40023830)  // clock enable: GPIO ports
#define RCC_APB1ENR REG(0x40023840)  // clock enable: TIM2, USART2
#define RCC_APB2ENR REG(0x40023844)  // clock enable: TIM1, ADC1
#define GPIOA_MODER REG(0x40020000)  // port A pin modes
#define GPIOA_AFRL  REG(0x40020020)  // port A alternate functions, pins 0-7
#define GPIOA_AFRH  REG(0x40020024)  // port A alternate functions, pins 8-15
#define GPIOB_MODER REG(0x40020400)  // port B pin modes
#define GPIOB_IDR   REG(0x40020410)  // port B pin levels (to see the disturbance)
#define GPIOB_AFRH  REG(0x40020424)  // port B alternate functions, pins 8-15
#define USART2_SR   REG(0x40004400)
#define USART2_DR   REG(0x40004404)
#define USART2_BRR  REG(0x40004408)
#define USART2_CR1  REG(0x4000440C)
#define TIM1_CR1    REG(0x40010000)  // TIM1 the PWM on D7
#define TIM1_EGR    REG(0x40010014)
#define TIM1_CCMR1  REG(0x40010018)
#define TIM1_CCER   REG(0x40010020)
#define TIM1_ARR    REG(0x4001002C)
#define TIM1_CCR1   REG(0x40010034)
#define TIM1_BDTR   REG(0x40010044)
#define TIM2_CR1    REG(0x40000000)  // TIM2: the disturbance on D6
#define TIM2_EGR    REG(0x40000014)
#define TIM2_CCMR2  REG(0x4000001C)
#define TIM2_CCER   REG(0x40000020)
#define TIM2_PSC    REG(0x40000028)
#define TIM2_ARR    REG(0x4000002C)
#define TIM2_CCR3   REG(0x4000003C)
#define ADC1_SR     REG(0x40012000)  // ADC1: reads A0 and A1
#define ADC1_CR2    REG(0x40012008)
#define ADC1_SMPR2  REG(0x40012010)
#define ADC1_SQR3   REG(0x40012034)
#define ADC1_DR     REG(0x4001204C)
#define SYST_CSR    REG(0xE000E010)  // SysTick: the 10 ms tick
#define SYST_RVR    REG(0xE000E014)
#define SYST_CVR    REG(0xE000E018)
#define SCB_CPACR   REG(0xE000ED88)  // turns on the floating-point unit

#define DEMCR       REG(0xE000EDFC)  // debug control: enables the cycle counter
#define DWT_CTRL    REG(0xE0001000)  // cycle counter on/off
#define DWT_CYCCNT  REG(0xE0001004)  // cycle counter: +1 every CPU clock cycle

#define RCC_CR      REG(0x40023800)  // clock control: oscillators and PLL on/off
#define RCC_PLLCFGR REG(0x40023804)  // PLL settings
#define RCC_CFGR    REG(0x40023808)  // clock configuration: which clock runs the CPU, bus dividers
#define FLASH_ACR   REG(0x40023C00)  // flash access control: wait states, caches
#define ADC_CCR     REG(0x40012304)  // ADC common control: ADC clock divider

#define SCB_VTOR    REG(0xE000ED08)  // where the CPU looks for the vector table
#define SCB_SHPR3   REG(0xE000ED20)  // SysTick priority
#define NVIC_ISER1  REG(0xE000E104)  // interrupt enable, interrupts 32-63

constexpr std::uint32_t PWM_TOP = 1000;
constexpr std::uint32_t DIST_PERIOD_MS = 2000;

constexpr std::uint32_t CPU_HZ = 84'000'000;
constexpr std::uint32_t APB1_HZ = CPU_HZ / 2;
constexpr std::uint32_t CYCLES_PER_US = CPU_HZ / 1'000'000;
constexpr std::uint32_t PERIOD_CYCLES = CPU_HZ / 1000 * PERIOD_MS;

constexpr std::uint32_t SLOT_A = 0x20010000;
constexpr std::uint32_t SLOT_B = 0x20014000;
constexpr std::uint32_t SLOT_SIZE = 0x4000;

volatile std::uint32_t tick;

const ControllerHeader* volatile active = nullptr;
extern const void* vector_table[55];

PiController degraded;
std::uint32_t degrade_tick;
std::uint32_t estimate_us;
std::uint32_t delta_max_us;

float u_next = 0.5f;

volatile bool degraded_active = true;

volatile float x1_now;
volatile float x2_now;
volatile float u_now;
volatile float target_now;

volatile std::uint32_t cycles_now;
volatile std::uint32_t cycles_max;
volatile std::uint32_t overruns;

struct LogEntry {
    std::int16_t target_mv;
    std::int16_t y_mv;
    std::int16_t x1_mv;
    std::int16_t u_permille;
    std::int16_t d_mv;
    std::int16_t mpc_us;
    std::int16_t mode;
};

constexpr std::uint32_t LOG_LEN = 1000;
LogEntry log_buf[LOG_LEN];
volatile std::uint32_t log_count;

void uart_putc(char c) {
    while (!(USART2_SR & (1u << 7))) {
    }
    USART2_DR = static_cast<std::uint8_t>(c);
}

void print(const char* s) {
    while (*s) {
        uart_putc(*s++);
    }
}

void print_num(std::int32_t v) {
    if (v < 0) {
        uart_putc('-');
        v = -1 * v;
    }

    char buf[11];
    int i = 10;
    buf[i] = '\0';

    do {
        buf[--i] = static_cast<char>('0' + v % 10);
        v /= 10;
    } while (v != 0);
    print(buf + i);
}

void print_mv(float volts) {
    print_num(static_cast<std::int32_t>(volts * 1000.0f));
    print(" mV");
}

float read_volts(std::uint32_t channel) {
    ADC1_SQR3 = channel; // A0 = channel 0, A1 = channel 1
    ADC1_CR2 = ADC1_CR2 | (1u << 30);
    for (int i = 0; i < 1000 && !(ADC1_SR & (1u << 1)); i++) {
    }

    return static_cast<float>(ADC1_DR & 0xFFF) * (3.3f / 4095.0f);
}

void set_duty(float u) {
    if (u < 0.0f) {
        u = 0.0f;
    }

    if (u > 1.0f) {
        u = 1.0f;
    }

    TIM1_CCR1 = static_cast<std::uint32_t>(u * PWM_TOP + 0.5f);
}

void clock_init() {
    FLASH_ACR = (1u << 8) | (1u << 9) | (1u << 10) | 2u;
    while ((FLASH_ACR & 0xFu) != 2u) {
    }

    RCC_PLLCFGR = (16u << 0)
                | (336u << 6)
                | (1u << 16)
                | (0u << 22)
                | (7u << 24);
    RCC_CR = RCC_CR | (1u << 24);
    while (!(RCC_CR & (1u << 25))) {
    }

    RCC_CFGR = (0u << 4) | (4u << 10) | (0u << 13) | 2u;
    while (((RCC_CFGR >> 2) & 0x3u) != 2u) {
    }
}

void hardware_init() {
    // Clocks for everything we use
    RCC_AHB1ENR = RCC_AHB1ENR | (1u << 0) | (1u << 1);     // GPIOA, GPIOB
    RCC_APB1ENR = RCC_APB1ENR | (1u << 0) | (1u << 17);    // TIM2, USART2
    RCC_APB2ENR = RCC_APB2ENR | (1u << 0) | (1u << 8);     // TIM1, ADC1

    // Pins: PA0 (A0), PA1 (A1) analog; PA2/PA3 USART2 TX/RX; PA8 (D7) TIM1; PB10 (D6) TIM2
    GPIOA_MODER = (GPIOA_MODER & ~((3u << 0) | (3u << 2) | (3u << 4) | (3u << 6) | (3u << 16)))
                | (3u << 0) | (3u << 2) | (2u << 4) | (2u << 6) | (2u << 16);
    GPIOA_AFRL = (GPIOA_AFRL & ~((0xFu << 8) | (0xFu << 12))) | (7u << 8) | (7u << 12);  // PA2, PA3: AF7 = USART2
    GPIOA_AFRH = (GPIOA_AFRH & ~0xFu) | 1u;                // PA8: AF1 = TIM1
    GPIOB_MODER = (GPIOB_MODER & ~(3u << 20)) | (2u << 20);
    GPIOB_AFRH = (GPIOB_AFRH & ~(0xFu << 8)) | (1u << 8);  // PB10: AF1 = TIM2

    // Serial port: 115200 baud, transmit only
    USART2_BRR = (APB1_HZ + 115200 / 2) / 115200;
    USART2_CR1 = (1u << 13) | (1u << 5) | (1u << 3) | (1u << 2);

    // ADC: 84-cycle sampling on channels 0 and 1, then switch it on
    ADC1_SMPR2 = 7u | (7u << 3);
    ADC_CCR = 1u << 16;
    ADC1_CR2 = 1;

    // PWM on D7: 16 MHz / 1000 = 16 kHz
    TIM1_ARR = PWM_TOP - 1;                                // count 0..999
    TIM1_CCR1 = 0;                                         // start at 0%
    TIM1_CCMR1 = 0x68;                                     // PWM mode 1
    TIM1_CCER = 1;                                         // output on
    TIM1_BDTR = 1u << 15;                                  // main output enable (TIM1 only)
    TIM1_EGR = 1;
    TIM1_CR1 = 0x81;                                       // start

    // Disturbance on D6: count milliseconds, high for the first half of each period
    TIM2_PSC = 8400 - 1;                                  // 16 MHz / 16000 = 1 count per ms
    TIM2_ARR = DIST_PERIOD_MS * 10 - 1;
    TIM2_CCR3 = DIST_PERIOD_MS * 10 / 2;
    TIM2_CCMR2 = 0x68;
    TIM2_CCER = 1u << 8;
    TIM2_EGR = 1;
    TIM2_CR1 = 0x81;

    // Cycle counter
    DEMCR = DEMCR | (1u << 24);
    DWT_CYCCNT = 0;
    DWT_CTRL = DWT_CTRL | 1u;
}

extern "C" void SysTick_Handler() {
    const std::uint32_t start = DWT_CYCCNT;

    const float u_applied = u_next;
    set_duty(u_applied);

    const float x1 = read_volts(1);
    const float x2 = read_volts(0);

    const std::uint32_t now_ms = tick * PERIOD_MS;
    const float target = ((now_ms / 5000) % 2) ? 1.9f : 1.4f;

    degraded_active = (active == nullptr);


    float u;

    if (degraded_active) {
        u = pi_step(degraded, x2, target);
    } else {
        u = active->step({x1, x2, target});
    }

    u_next = u;

    const std::uint32_t cycles = DWT_CYCCNT - start;
    if (cycles > cycles_max) {
        cycles_max = cycles;
    }
    if (cycles > PERIOD_CYCLES) {
        overruns = overruns + 1;
    }

    if (log_count < LOG_LEN && now_ms % 10 == 0) {
        LogEntry& e = log_buf[log_count];
        e.target_mv = static_cast<std::int16_t>(target * 1000.0f);
        e.y_mv = static_cast<std::int16_t>(x2 * 1000.0f);
        e.x1_mv = static_cast<std::int16_t>(x1 * 1000.0f);
        e.u_permille = static_cast<std::int16_t>(u_applied * 1000.0f);
        e.d_mv = (GPIOB_IDR & (1u << 10)) ? 3300 : 0;
        e.mpc_us = static_cast<std::int16_t>(cycles / CYCLES_PER_US);
        e.mode = degraded_active ? 0 : static_cast<std::int16_t>(active->version);
        log_count = log_count + 1;
    }

    x1_now = x1;
    x2_now = x2;
    u_now = u_applied;
    target_now = target;
    cycles_now = cycles;
    tick = tick + 1;
}

std::uint8_t rx_head[6];
std::uint8_t* rx_slot;
std::uint32_t rx_len;
volatile std::uint32_t rx_count;
volatile std::uint32_t rx_last_tick;
volatile bool rx_done;
volatile std::uint32_t rx_start_tick;
volatile std::uint32_t rx_start_cycles;
volatile std::uint32_t rx_end_cycles;


extern "C" void USART2_IRQHandler() {
    (void)USART2_SR;    // reading SR then DR also clears an overrun
    const std::uint8_t b = static_cast<std::uint8_t>(USART2_DR);
    rx_last_tick = tick;
    if (rx_done) {
        return;         // last image not checked yet
    }
    if (rx_count < 6) {
        rx_head[rx_count] = b;
        rx_count = (rx_head[0] == 'U' || rx_head[0] == 'D') ? rx_count + 1 : 0;
        if (rx_count == 6) {
            rx_len = rx_head[2] | (rx_head[3] << 8) | (rx_head[4] << 16) | (rx_head[5] << 24);
            rx_slot = reinterpret_cast<std::uint8_t*>(rx_head[1] == 'A' ? SLOT_A : SLOT_B);
            const bool bad = (rx_head[1] != 'A' && rx_head[1] != 'B') || rx_len == 0 || rx_len > SLOT_SIZE
                          || rx_slot == reinterpret_cast<const std::uint8_t*>(active);
            if (bad) {
                rx_count = 0;
            } else {
                rx_start_tick = tick;
                rx_start_cycles = DWT_CYCCNT;
            }
        }
        return;
    }
    rx_slot[rx_count - 6] = b;
    rx_count = rx_count + 1;
    rx_done = (rx_count == 6 + rx_len);
    if (rx_done) {
        rx_end_cycles = DWT_CYCCNT;
    }
}

// CRC-32 as in zlib, with the header's crc field counted as zero
std::uint32_t crc32(const std::uint8_t* p, std::uint32_t n) {
    std::uint32_t c = 0xFFFFFFFFu;
    for (std::uint32_t i = 0; i < n; i++) {
        c ^= (i >= 8 && i < 12) ? 0 : p[i];
        for (int k = 0; k < 8; k++) {
            c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
        }
    }
    return ~c;
}

void print_field(const char* name, std::uint32_t value) {
    print(name);
    print_num(static_cast<std::int32_t>(value));
}


void check_upload() {
    if (estimate_us == 0 && rx_count >= 6 + sizeof(ControllerHeader)) {
        const auto* h = reinterpret_cast<const ControllerHeader*>(rx_slot);
        const float cpu_left = (rx_head[0] == 'D') ? 1.0f : 1.0f - static_cast<float>(cycles_max) / PERIOD_CYCLES;
        const float work_us = rx_len * 100.0f / CYCLES_PER_US + h->init_us;
        estimate_us = rx_len * 90
                    + static_cast<std::uint32_t>(work_us / cpu_left)
                    + 10000
                    + PERIOD_MS * 1000;
        delta_max_us = (target_now > 1.65f) ? DELTA_MAX_US_1V9 : DELTA_MAX_US_1V4;
    }

    if (rx_head[0] == 'D' && estimate_us != 0 && estimate_us <= delta_max_us && active != nullptr) {
        pi_init(degraded);
        asm volatile("cpsid i");
        active = nullptr;
        degrade_tick = tick;
        asm volatile("cpsie i");
    }

    if (rx_done) {
        const std::uint32_t t0 = DWT_CYCCNT;
        const bool refused = estimate_us > delta_max_us;
        const auto* h = reinterpret_cast<const ControllerHeader*>(rx_slot);
        const bool ok = h->magic == MAGIC
                     && reinterpret_cast<std::uint32_t>(h->end) == reinterpret_cast<std::uint32_t>(rx_slot) + rx_len
                     && crc32(rx_slot, rx_len) == h->crc;
        const std::uint32_t t1 = DWT_CYCCNT;
        std::uint32_t t2 = t1, switch_tick = 0, wait = 0;
        if (ok && !refused) {
            asm volatile("dsb\n isb");
            h->init();
            t2 = DWT_CYCCNT;
            asm volatile("cpsid i");                    // no tick between these three lines
            active = h;
            switch_tick = tick;
            wait = SYST_CVR;                            // cycles left until the next tick
            asm volatile("cpsie i");
        }
        print(refused ? "# load refused " : ok ? "# load ok " : "# load failed ");
        uart_putc(static_cast<char>(rx_head[1]));
        if (refused) {
            print_field(" estimate_us ", estimate_us);
            print_field(" max_us ", delta_max_us);
        } else if (ok) {
            print_field(" v", h->version);
            print_field(" start_ms ", rx_start_tick * PERIOD_MS);
            print_field(" switch_ms ", switch_tick * PERIOD_MS);
            print_field(" transfer_us ", (rx_end_cycles - rx_start_cycles) / CYCLES_PER_US);
            print_field(" pickup_us ", (t0 - rx_end_cycles) / CYCLES_PER_US);
            print_field(" check_us ", (t1 - t0) / CYCLES_PER_US);
            print_field(" init_us ", (t2 - t1) / CYCLES_PER_US);
            print_field(" wait_us ", wait / CYCLES_PER_US);

            if (rx_head[0] == 'D') {
                print_field(" degrade_ms ", degrade_tick * PERIOD_MS);
            }
            print_field(" estimate_us ", estimate_us);
            print_field(" total_us ", (t2 - rx_start_cycles + wait) / CYCLES_PER_US);
        }
        print("\r\n");
        rx_count = 0;
        estimate_us = 0;
        rx_done = false;
    }
    if (rx_count != 0 && tick - rx_last_tick > 1000 / PERIOD_MS) {
        rx_count = 0;                                   // transfer stalled: start over
        estimate_us = 0;
    }
}

void dump_log() {
    print("# period_ms ");
    print_num(PERIOD_MS);
    print("\r\n# log start\r\n");
    print("t_ms,target_mv,y_mv,x1_mv,u_permille,d_mv,mpc_us,mode\r\n");
    for (std::uint32_t i = 0; i < LOG_LEN; i++) {
        const LogEntry& e = log_buf[i];
        print_num(static_cast<std::int32_t>(i * 10));
        print(",");
        print_num(e.target_mv);
        print(",");
        print_num(e.y_mv);
        print(",");
        print_num(e.x1_mv);
        print(",");
        print_num(e.u_permille);
        print(",");
        print_num(e.d_mv);
        print(",");
        print_num(e.mpc_us);
        print(",");
        print_num(e.mode);
        print("\r\n");
    }
    print("# log end\r\n");
}

int main() {
    clock_init();
    hardware_init();
    print("\r\nbase running, no controller loaded\r\n");
    pi_init(degraded);

    vector_table[16 + 38] = reinterpret_cast<const void*>(USART2_IRQHandler);
    NVIC_ISER1 = 1u << (38 - 32);                       // USART2 is interrupt 38
    SCB_SHPR3 = 0x10u << 24;                            // SysTick below USART2, so no byte is lost

    SYST_RVR = PERIOD_CYCLES - 1;
    SYST_CVR = 0;
    SYST_CSR = 0x7;

    std::uint32_t next_print = 0;
    bool log_sent = false;

    while (true) {
        check_upload();

        if (log_count == LOG_LEN && !log_sent) {
            dump_log();
            log_sent = true;
        }

        if (tick < next_print) {
            continue;
        }
        next_print = tick + 500 / PERIOD_MS;

        const std::uint32_t cycles = cycles_now;
        if (degraded_active) {
            print("[PI ]  ");
        } else {
            print("[V");
            print_num(static_cast<std::int32_t>(active->version));
            print("]  ");
        }

        print("target: ");
        print_mv(target_now);
        print("  y  ");
        print_mv(x2_now);
        print("  x1  ");
        print_mv(x1_now);
        print("  u  ");
        print_num(static_cast<std::int32_t>(u_now * 1000.0f));
        print("/1000  D6 ");
        print((GPIOB_IDR & (1u << 10)) ? "high" : "low ");
        print("  mpc ");
        print_num(static_cast<std::int32_t>(cycles / CYCLES_PER_US));          // 16 cycles = 1 us
        print(" us = ");
        print_num(static_cast<std::int32_t>(100 * cycles / PERIOD_CYCLES));
        print("% (max ");
        print_num(static_cast<std::int32_t>(100 * cycles_max / PERIOD_CYCLES));
        print("%)");
        if (overruns) {
            print("  OVERRUNS ");
            print_num(static_cast<std::int32_t>(overruns));
        }
        print("\r\n");
    }

    return 0;
}

extern "C" std::uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;


// Runs from flash: copies everything else into RAM, then never touches flash again
extern "C" [[gnu::section(".boot")]] void Reset_Handler() {
    SCB_CPACR = SCB_CPACR | (0xFu << 20);
    asm volatile("dsb\n isb");
    std::uint32_t* src = &_sidata;
    for (std::uint32_t* dst = &_sdata; dst < &_edata;) {
        *dst++ = *src++;
    }
    for (std::uint32_t* dst = &_sbss; dst < &_ebss;) {
        *dst++ = 0;
    }
    SCB_VTOR = reinterpret_cast<std::uint32_t>(vector_table);
    main();
    while (true) {
    }
}
extern "C" void Fault_Handler() {
    while (true) {
    }
}

[[gnu::section(".boot_vectors"), gnu::used]]
const void* const boot_vectors[2] = {&_estack, reinterpret_cast<const void*>(Reset_Handler)};

// The real vector table, in RAM: stack pointer, reset, 13 core exceptions, SysTick (entry 15)
alignas(256) const void* vector_table[55] = {
    &_estack,
    reinterpret_cast<const void*>(Reset_Handler),
    reinterpret_cast<const void*>(Fault_Handler),   // NMI
    reinterpret_cast<const void*>(Fault_Handler),   // HardFault
    reinterpret_cast<const void*>(Fault_Handler),   // MemManage
    reinterpret_cast<const void*>(Fault_Handler),   // BusFault
    reinterpret_cast<const void*>(Fault_Handler),   // UsageFault
    nullptr, nullptr, nullptr, nullptr,
    reinterpret_cast<const void*>(Fault_Handler),   // SVCall
    reinterpret_cast<const void*>(Fault_Handler),   // DebugMon
    nullptr,
    reinterpret_cast<const void*>(Fault_Handler),   // PendSV
    reinterpret_cast<const void*>(SysTick_Handler),
};
