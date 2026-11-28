#include <sam.h>
#include <stdint.h>
#include <stdbool.h>

// ---------------- configuration ----------------
#define WINDOW_SECONDS   30u
#define RTC_TICKS_PER_S  32768u            // OSCULP32K nominal (DIV1)
#define SD_CS_BIT        (1u << 14)        // PA14 = SD chip select
#define BAUD_400KHZ      59u               // fSCK = 48 MHz / (2*(BAUD+1))
#define BAUD_12MHZ       1u

// ---------- Raw SERCOM5 UART (MKR Zero: pin 14 = TX/PB22, pin 13 = RX/PB23) ----------
static void uart_init(void) {
    // Route PB22/PB23 to SERCOM5 (peripheral function D = 3)
    PORT->Group[1].PINCFG[22].reg |= PORT_PINCFG_PMUXEN;
    PORT->Group[1].PINCFG[23].reg |= PORT_PINCFG_PMUXEN;
    PORT->Group[1].PMUX[11].reg = PORT_PMUX_PMUXE(3) | PORT_PMUX_PMUXO(3);

    // Power and clock SERCOM5 from GCLK0 (48 MHz)
    PM->APBCMASK.reg |= PM_APBCMASK_SERCOM5;
    GCLK->CLKCTRL.reg = GCLK_CLKCTRL_CLKEN | GCLK_CLKCTRL_GEN_GCLK0 | GCLK_CLKCTRL_ID_SERCOM5_CORE;
    while (GCLK->STATUS.bit.SYNCBUSY);

    // Reset, then configure: internal clock, TX on PAD2, RX on PAD3, LSB first
    SERCOM5->USART.CTRLA.reg = SERCOM_USART_CTRLA_SWRST;
    while (SERCOM5->USART.SYNCBUSY.bit.SWRST);

    SERCOM5->USART.CTRLA.reg = SERCOM_USART_CTRLA_DORD |
                               SERCOM_USART_CTRLA_MODE(1) |
                               SERCOM_USART_CTRLA_RXPO(3) |
                               SERCOM_USART_CTRLA_TXPO(1);
    SERCOM5->USART.CTRLB.reg = SERCOM_USART_CTRLB_TXEN | SERCOM_USART_CTRLB_RXEN;
    while (SERCOM5->USART.SYNCBUSY.bit.CTRLB);

    SERCOM5->USART.BAUD.reg = 63019;            // 115200 baud @ 48 MHz
    SERCOM5->USART.CTRLA.bit.ENABLE = 1;
    while (SERCOM5->USART.SYNCBUSY.bit.ENABLE);
}

static void uart_puts(const char *s) {
    while (*s) {
        while (!SERCOM5->USART.INTFLAG.bit.DRE);
        SERCOM5->USART.DATA.reg = (uint8_t)*s++;
    }
    while (!SERCOM5->USART.INTFLAG.bit.TXC);    // let the last byte finish
}

// ---------------- LED (PB08) and software delay ----------------
static inline void ledOn(void)  { PORT->Group[1].OUTSET.reg = PORT_PB08; }
static inline void ledOff(void) { PORT->Group[1].OUTCLR.reg = PORT_PB08; }

static void busyMs(uint32_t ms) {          // rough delay at 48 MHz; markers only
    while (ms--) {
        for (volatile uint32_t i = 0; i < 4800; i++) { __NOP(); }
    }
}

static void blinkCode(uint8_t n) {
    while (n--) { ledOn(); busyMs(250); ledOff(); busyMs(250); }
    busyMs(1000);
}

static void errorBlink(void) {
    for (uint8_t i = 0; i < 20; i++) { ledOn(); busyMs(80); ledOff(); busyMs(80); }
}

// ---------------- RTC: measurement window timer / standby wake-up ----------------
static volatile uint8_t windowDone = 0;

static inline void gclkSync(void) { while (GCLK->STATUS.bit.SYNCBUSY); }
static inline void rtcSync(void)  { while (RTC->MODE0.STATUS.bit.SYNCBUSY); }

static void rtc_init(void) {
    // GCLK generator 4 <- OSCULP32K, keep running in standby
    GCLK->GENDIV.reg  = GCLK_GENDIV_ID(4) | GCLK_GENDIV_DIV(1);
    gclkSync();
    GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(4) | GCLK_GENCTRL_SRC_OSCULP32K |
                        GCLK_GENCTRL_GENEN | GCLK_GENCTRL_RUNSTDBY;
    gclkSync();
    // RTC peripheral clock <- GCLK4
    GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID_RTC | GCLK_CLKCTRL_GEN_GCLK4 | GCLK_CLKCTRL_CLKEN;
    gclkSync();

    PM->APBAMASK.reg |= PM_APBAMASK_RTC;

    RTC->MODE0.CTRL.reg = RTC_MODE0_CTRL_SWRST;
    rtcSync();
    RTC->MODE0.CTRL.reg = RTC_MODE0_CTRL_MODE_COUNT32 | RTC_MODE0_CTRL_PRESCALER_DIV1;
    rtcSync();
    RTC->MODE0.COMP[0].reg = WINDOW_SECONDS * RTC_TICKS_PER_S;
    rtcSync();
    RTC->MODE0.INTENSET.reg = RTC_MODE0_INTENSET_CMP0;
    NVIC_EnableIRQ(RTC_IRQn);
    RTC->MODE0.CTRL.reg |= RTC_MODE0_CTRL_ENABLE;
    rtcSync();
}

extern "C" void RTC_Handler(void) {
    if (RTC->MODE0.INTFLAG.reg & RTC_MODE0_INTFLAG_CMP0) {
        RTC->MODE0.INTFLAG.reg = RTC_MODE0_INTFLAG_CMP0;   // clear flag
        windowDone = 1;
    }
}

static void startWindow(void) {
    RTC->MODE0.COUNT.reg = 0;              // restart; compare fires after WINDOW_SECONDS
    rtcSync();
    RTC->MODE0.INTFLAG.reg = RTC_MODE0_INTFLAG_CMP0;
    windowDone = 0;
}

// ---------------- SERCOM4 SPI master + minimal SD (SPI mode) ----------------
// MKR Zero SD: PA12 = MOSI (PAD0), PA13 = SCK (PAD1), PA14 = CS, PA15 = MISO (PAD3)
static void spiBaud(uint8_t baud) {
    SERCOM4->SPI.CTRLA.reg &= ~SERCOM_SPI_CTRLA_ENABLE;
    while (SERCOM4->SPI.SYNCBUSY.reg);
    SERCOM4->SPI.BAUD.reg = baud;
    SERCOM4->SPI.CTRLA.reg |= SERCOM_SPI_CTRLA_ENABLE;
    while (SERCOM4->SPI.SYNCBUSY.reg);
}

static void spiInit(void) {
    PM->APBCMASK.reg |= PM_APBCMASK_SERCOM4;
    GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID_SERCOM4_CORE | GCLK_CLKCTRL_GEN_GCLK0 | GCLK_CLKCTRL_CLKEN;
    gclkSync();

    // PA12/PA13 (PMUX[6]) and PA15 (PMUX[7], odd) -> function D (3)
    PORT->Group[0].PMUX[6].reg = PORT_PMUX_PMUXE(3) | PORT_PMUX_PMUXO(3);
    PORT->Group[0].PMUX[7].reg = PORT_PMUX_PMUXO(3);
    PORT->Group[0].PINCFG[12].reg = PORT_PINCFG_PMUXEN;                    // MOSI
    PORT->Group[0].PINCFG[13].reg = PORT_PINCFG_PMUXEN;                    // SCK
    PORT->Group[0].PINCFG[15].reg = PORT_PINCFG_PMUXEN | PORT_PINCFG_INEN; // MISO
    PORT->Group[0].DIRSET.reg = SD_CS_BIT;                                 // CS output
    PORT->Group[0].OUTSET.reg = SD_CS_BIT;                                 // CS high

    SERCOM4->SPI.CTRLA.reg = SERCOM_SPI_CTRLA_SWRST;
    while (SERCOM4->SPI.CTRLA.bit.SWRST || SERCOM4->SPI.SYNCBUSY.reg);

    SERCOM4->SPI.CTRLA.reg = SERCOM_SPI_CTRLA_MODE_SPI_MASTER |
                             SERCOM_SPI_CTRLA_DOPO(0) |        // MOSI = PAD0, SCK = PAD1
                             SERCOM_SPI_CTRLA_DIPO(3);         // MISO = PAD3
    SERCOM4->SPI.CTRLB.reg = SERCOM_SPI_CTRLB_RXEN | SERCOM_SPI_CTRLB_CHSIZE(0);
    while (SERCOM4->SPI.SYNCBUSY.reg);
    spiBaud(BAUD_400KHZ);
}

static uint8_t spiXfer(uint8_t b) {
    while (!SERCOM4->SPI.INTFLAG.bit.DRE);
    SERCOM4->SPI.DATA.reg = b;
    while (!SERCOM4->SPI.INTFLAG.bit.RXC);
    return (uint8_t)SERCOM4->SPI.DATA.reg;
}

static inline void csLow(void)  { PORT->Group[0].OUTCLR.reg = SD_CS_BIT; }
static inline void csHigh(void) { PORT->Group[0].OUTSET.reg = SD_CS_BIT; spiXfer(0xFF); }

static uint8_t sdCmd(uint8_t cmd, uint32_t arg, uint8_t crc) {
    spiXfer(0xFF);
    spiXfer(0x40 | cmd);
    spiXfer((uint8_t)(arg >> 24));
    spiXfer((uint8_t)(arg >> 16));
    spiXfer((uint8_t)(arg >> 8));
    spiXfer((uint8_t)arg);
    spiXfer(crc);
    uint8_t r = 0xFF;
    for (uint8_t i = 0; i < 10; i++) {          // wait for R1 (MSB = 0)
        r = spiXfer(0xFF);
        if (!(r & 0x80)) break;
    }
    return r;
}

static bool sdHighCapacity = false;

static bool sdInit(void) {
    spiBaud(BAUD_400KHZ);
    PORT->Group[0].OUTSET.reg = SD_CS_BIT;
    for (uint8_t i = 0; i < 10; i++) spiXfer(0xFF);     // >= 74 clocks, CS high

    csLow();
    if (sdCmd(0, 0, 0x95) != 0x01) { csHigh(); return false; }   // GO_IDLE_STATE

    bool v2 = (sdCmd(8, 0x1AA, 0x87) == 0x01);                    // SEND_IF_COND
    if (v2) {
        uint8_t r7[4];
        for (uint8_t i = 0; i < 4; i++) r7[i] = spiXfer(0xFF);
        if (r7[2] != 0x01 || r7[3] != 0xAA) { csHigh(); return false; }
    }

    uint8_t r;
    uint16_t tries = 0;
    do {                                                          // ACMD41 until ready
        sdCmd(55, 0, 0xFF);
        r = sdCmd(41, v2 ? 0x40000000UL : 0, 0xFF);
    } while (r != 0x00 && ++tries < 5000);
    if (r != 0x00) { csHigh(); return false; }

    sdHighCapacity = false;
    if (v2 && sdCmd(58, 0, 0xFF) == 0x00) {                       // READ_OCR
        uint8_t ocr[4];
        for (uint8_t i = 0; i < 4; i++) ocr[i] = spiXfer(0xFF);
        sdHighCapacity = (ocr[0] & 0x40) != 0;                    // CCS bit
    }
    csHigh();
    spiBaud(BAUD_12MHZ);                                          // fast clock for streaming
    return true;
}

static uint8_t sdBuf[512];

static bool sdReadBlock(uint32_t block, uint32_t *checksum) {
    csLow();
    if (sdCmd(17, sdHighCapacity ? block : block * 512UL, 0xFF) != 0x00) { csHigh(); return false; }
    uint8_t tok;
    uint32_t t = 100000;
    do { tok = spiXfer(0xFF); } while (tok == 0xFF && --t);
    if (tok != 0xFE) { csHigh(); return false; }
    uint32_t sum = 0;
    for (uint16_t i = 0; i < 512; i++) { sdBuf[i] = spiXfer(0xFF); sum += sdBuf[i]; }
    spiXfer(0xFF); spiXfer(0xFF);                                 // discard CRC
    csHigh();
    *checksum += sum;
    return true;
}

// ---------------- the three power modes ----------------
static void runStandby(void) {
    startWindow();
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;        // deep sleep = STANDBY on SAMD21
    while (!windowDone) {
        __DSB();
        __WFI();                              // woken by RTC compare match
    }
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
}

static void runOnNormal(void) {
    volatile float x = 0.0f;
    startWindow();
    while (!windowDone) {
        x = x * 0.99f + 1.0f;                 // minimal calculation
        for (volatile uint32_t i = 0; i < 20000; i++) { __NOP(); }
    }
}

static void runOnMaximum(void) {
    spiInit();
    bool ok = sdInit();                       // initialisation done BEFORE the window
    if (!ok) errorBlink();                    // fast blink = SD not found

    uint32_t block = 0, checksum = 0;
    startWindow();
    while (!windowDone) {
        if (ok) { sdReadBlock(block++ & 0x3FF, &checksum); }
        else    { spiXfer(0xAA); }            // fallback: keep SPI bus busy
    }
    csLow(); csHigh();                        // leave card deselected
}

int main(void) {
    // Initialize standard microcontroller system clocks (48MHz layout)
    SystemInit();
    uart_init();

    PORT->Group[1].DIRSET.reg = PORT_PB08;    // LED output
    ledOff();
    rtc_init();

    uart_puts("\r\nPower-mode test: 5 s to switch to shunt supply\r\n");
    busyMs(5000);                             // time to unplug USB and connect the shunt

    while (1) {
        uart_puts("STANDBY\r\n");
        blinkCode(1);  runStandby();

        uart_puts("ON-NORMAL\r\n");
        blinkCode(2);  runOnNormal();

        uart_puts("ON-MAXIMUM\r\n");
        blinkCode(3);  runOnMaximum();
    }

    return 0;
}

// Retain underlying framework linkages to keep compilation targets happy
extern "C" {
  void setup() {
    // Left completely blank
  }
  void loop() {
    // Left completely blank
  }
}