#include "stm32.h"
#include "xtron_cf2.h"
#include "fat_ro.h"
#include "fx_store.h"
#include "fx_cats.h"
#include "usb_cdc.h"
#include "arduboy_rt.h"
#include "avr_interp.h"
#include "avr_jit.h"

#include <string.h>

/* ============================================================================
 * Direct STM32F412 GPIO + SPI1 + ST7735 (RGB565) Driver for Ovobot Xtron Pro
 * Verified directly against Xtron Pro CONFIG.BIN (0x08007C00):
 *   SPI1: SCK=PA5, MOSI=PA7, CS=PB12, DC=PB4, RST=PC12, BL=PB9
 *   Display: 160x128, MADCTL=0x40 (column-major: CASET=Y, RASET=X), FRMCTR1=0x0603
 *   Buttons (active-low): UP=PC9, DOWN=PC11, LEFT=PC10, RIGHT=PC8, A=PC0, B=PC1, MENU=PA4
 *   LEDs: RED=PB0, BLUE=PB1
 *   Audio: PA8 (TIM1_CH1), Speaker Amp: PB5
 * ============================================================================ */

/* Keep codal-xtron's 84 MHz PLL so SPI1 runs at 21 MHz (<= CONFIG.BIN's 22 MHz limit;
 * 24 MHz at 96 MHz CPU overclocks the ST7735 SPI bus and causes horizontal stripe glitches). */

static inline GPIO_TypeDef *gpio_port(uint32_t pin) {
    switch ((pin >> 4) & 0x0Fu) {
        case 0: return GPIOA;
        case 1: return GPIOB;
        case 2: return GPIOC;
        case 3: return GPIOD;
        default: return GPIOA;
    }
}

static inline uint16_t gpio_mask(uint32_t pin) {
    return (uint16_t)(1u << (pin & 0x0Fu));
}

static void gpio_enable_all_clocks() {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
}

static void gpio_init_out(uint32_t pin, int initial) {
    GPIO_TypeDef *port = gpio_port(pin);
    uint16_t mask = gpio_mask(pin);
    HAL_GPIO_WritePin(port, mask, initial ? GPIO_PIN_SET : GPIO_PIN_RESET);
    GPIO_InitTypeDef cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.Pin = mask;
    cfg.Mode = GPIO_MODE_OUTPUT_PP;
    cfg.Pull = GPIO_NOPULL;
    cfg.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(port, &cfg);
}

static void gpio_init_in_pullup(uint32_t pin) {
    GPIO_TypeDef *port = gpio_port(pin);
    uint16_t mask = gpio_mask(pin);
    GPIO_InitTypeDef cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.Pin = mask;
    cfg.Mode = GPIO_MODE_INPUT;
    cfg.Pull = GPIO_PULLUP;
    cfg.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &cfg);
}

static inline void gpio_write(uint32_t pin, int val) {
    HAL_GPIO_WritePin(gpio_port(pin), gpio_mask(pin), val ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static inline int gpio_read(uint32_t pin) {
    return HAL_GPIO_ReadPin(gpio_port(pin), gpio_mask(pin)) == GPIO_PIN_SET ? 1 : 0;
}

/* Display & External SPI Flash pins (loaded from CF2 with verified Xtron Pro defaults) */
static uint32_t PIN_SCK      = PA_5;
static uint32_t PIN_MISO     = PA_6;
static uint32_t PIN_MOSI     = PA_7;
static uint32_t PIN_CS       = PB_12;
static uint32_t PIN_FLASH_CS = PB_2;
static uint32_t PIN_DC       = PB_4;
static uint32_t PIN_RST      = PC_12;
static uint32_t PIN_BL       = PB_9;
static int      BL_ON        = 1;

static uint32_t PIN_UP    = PC_9;
static uint32_t PIN_DOWN  = PC_11;
static uint32_t PIN_LEFT  = PC_10;
static uint32_t PIN_RIGHT = PC_8;
static uint32_t PIN_A     = PC_0;
static uint32_t PIN_B     = PC_1;
static uint32_t PIN_MENU  = PA_4;
static uint32_t PIN_MENU2 = PB_13; /* Left touch button '<' (CFG_PIN_BTN_MENU2 = 74) */
static uint32_t PIN_LEDR     = PB_0;
static uint32_t PIN_LEDB     = PB_1;
static uint32_t PIN_AUDIO    = PA_8;  /* TIM1_CH1 (AF1) */
static uint32_t PIN_SPK_AMP  = PB_5;  /* Speaker amplifier enable */

/* Volume levels: 0=OFF (default), 1=LOW (0.5us), 2=MED (2us), 3=HIGH (7us) */
static int g_sound_vol = 0;
/* Backlight levels: 0=10%, 1=25%, 2=50%, 3=75% (default), 4=100% */
static int g_bl_level  = 3;
/* Debug HUD: 0 = OFF (default), 1 = ON */
static int g_hud_on    = 0;
/* Display scale: 0 = 1X (128x64 pixel-exact, default), 1 = 1.25X (160x80 full-width) */
static int g_scale_full = 0;
/* Button mapping: 1 = swap A/B (default, matches physical Arduboy layout), 0 = native */
static int g_swap_ab   = 1;

/* ============================================================================
 * STM32F412 Internal VREFINT (ADC1_IN17) Low-Battery Monitor
 * - While LiPo > ~3.5 V, the 3.3 V regulator keeps VDDA flat at ~3.30 V.
 * - In the final ~5-10% (< ~3.4 V), VDDA sags below 3.22 V -> gentle red blink!
 * ============================================================================ */
static uint32_t g_vdda_mv      = 3300u;
static uint8_t  g_low_batt     = 0;
static uint8_t  g_low_batt_cnt = 0;
static uint32_t g_batt_last_ms = 0;

static void batt_init() {
    __HAL_RCC_ADC1_CLK_ENABLE();
    ADC->CCR = ADC_CCR_TSVREFE | ADC_CCR_ADCPRE_0; /* PCLK2/4 = 21 MHz, enable VREFINT */
    ADC1->CR1 = 0;                                  /* 12-bit resolution */
    ADC1->SMPR1 = (7u << 21);                       /* CH17 = 480 cycles (~22.8 us > 10 us min) */
    ADC1->SQR1 = 0;                                 /* 1 conversion in sequence */
    ADC1->SQR3 = 17u;                               /* Channel 17 = VREFINT */
    ADC1->CR2 = ADC_CR2_ADON;                       /* Power on ADC1 */
}

static uint32_t batt_read_vdda_mv() {
    uint32_t sum = 0;
    for (int i = 0; i < 4; i++) {
        ADC1->SR &= ~ADC_SR_EOC;
        ADC1->CR2 |= ADC_CR2_SWSTART;
        uint32_t guard = 20000u;
        while (!(ADC1->SR & ADC_SR_EOC) && --guard) {}
        sum += (uint32_t)(ADC1->DR & 0x0FFFu);
    }
    uint32_t avg = sum >> 2;
    if (avg < 500u) return 3300u;
    /* STM32F412 factory VREFINT calibration @ 3.300 V (address 0x1FFF7A2A) */
    uint16_t cal = *(const volatile uint16_t *)0x1FFF7A2Au;
    if (cal < 1000u || cal > 2000u) cal = 1502u; /* Fallback: nominal 1.21 V */
    return (3300u * (uint32_t)cal) / avg;
}

static void batt_update_led(uint32_t now) {
    if (now - g_batt_last_ms >= 2000u) {
        g_batt_last_ms = now;
        g_vdda_mv = batt_read_vdda_mv();
        if (g_vdda_mv > 1800u && g_vdda_mv < 3220u) {
            if (g_low_batt_cnt < 3u) g_low_batt_cnt++;
            if (g_low_batt_cnt >= 3u) g_low_batt = 1;
        } else if (g_vdda_mv >= 3250u) {
            g_low_batt_cnt = 0;
            g_low_batt = 0;
        }
    }
    gpio_write(PIN_LEDB, 0);
    gpio_write(PIN_LEDR, (g_low_batt && ((now % 2000u) < 120u)) ? 1 : 0);
}

/* Direct TIM4_CH4 (PB9, AF2) 1 kHz flicker-free PWM backlight controller */
static void backlight_set_level(int lvl) {
    static const uint16_t BL_DUTY[5] = { 100u, 250u, 500u, 750u, 1000u };
    if (lvl < 0) lvl = 0;
    if (lvl > 4) lvl = 4;
    g_bl_level = lvl;
    uint16_t duty = BL_DUTY[lvl];
    if (!BL_ON) duty = (uint16_t)(1000u - duty);
    TIM4->CCR4 = duty;
}

static void backlight_init() {
    if (PIN_BL == PB_9) {
        __HAL_RCC_TIM4_CLK_ENABLE();
        GPIO_InitTypeDef cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.Pin = gpio_mask(PIN_BL);
        cfg.Mode = GPIO_MODE_AF_PP;
        cfg.Pull = GPIO_NOPULL;
        cfg.Speed = GPIO_SPEED_FREQ_LOW;
        cfg.Alternate = GPIO_AF2_TIM4;
        HAL_GPIO_Init(gpio_port(PIN_BL), &cfg);

        TIM4->CR1 = 0;
        TIM4->PSC = 83u;    /* 84 MHz / 84 = 1 MHz */
        TIM4->ARR = 999u;   /* 1 kHz PWM */
        TIM4->CCMR2 = (6u << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE; /* PWM Mode 1 + Preload */
        TIM4->CCER = TIM_CCER_CC4E;
        backlight_set_level(g_bl_level);
        TIM4->EGR = TIM_EGR_UG;
        TIM4->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
    } else {
        gpio_write(PIN_BL, BL_ON);
    }
}

/* Direct TIM1_CH1 (PA8) 4 MHz PWM buzzer driver + PB5 speaker amp enable */
static uint32_t g_audio_last_hz = 0;

static void audio_init() {
    gpio_init_out(PIN_SPK_AMP, 0); /* Keep amp muted until a tone plays */

    __HAL_RCC_TIM1_CLK_ENABLE();
    GPIO_InitTypeDef cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.Pin = gpio_mask(PIN_AUDIO);
    cfg.Mode = GPIO_MODE_AF_PP;
    cfg.Pull = GPIO_NOPULL;
    cfg.Speed = GPIO_SPEED_FREQ_LOW;
    cfg.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(gpio_port(PIN_AUDIO), &cfg);

    TIM1->CR1 = 0;
    TIM1->PSC = 20u; /* 84 MHz / 21 = 4 MHz (0.25 us per tick for ultra-quiet narrow pulses) */
    TIM1->ARR = 4000u;
    TIM1->CCR1 = 0u;
    TIM1->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE; /* PWM Mode 1 + Preload */
    TIM1->CCER = TIM_CCER_CC1E;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
    g_audio_last_hz = 0;
}

static void audio_set_tone(uint32_t hz) {
    if (g_sound_vol == 0 || hz < 20u || hz > 20000u) {
        if (g_audio_last_hz != 0) {
            TIM1->CCR1 = 0u;
            gpio_write(PIN_SPK_AMP, 0);
            g_audio_last_hz = 0;
        }
        return;
    }
    if (hz != g_audio_last_hz) {
        uint32_t period = 4000000u / hz;
        if (period < 200u) period = 200u;
        if (period > 65535u) period = 65535u;
        /* Fixed narrow pulse widths at 4 MHz (0.25 us/tick) for consistent, gentle volume:
         * LOW = 0.5 us (2 ticks), MED = 2.0 us (8 ticks), HIGH = 7.0 us (28 ticks) */
        uint32_t pulse = (g_sound_vol == 1) ? 2u : (g_sound_vol == 2) ? 8u : 28u;
        if (pulse > (period >> 2)) pulse = period >> 2;
        if (pulse < 1u) pulse = 1u;
        TIM1->ARR = (uint16_t)(period - 1u);
        TIM1->CCR1 = (uint16_t)pulse;
        if (TIM1->CNT >= TIM1->ARR) TIM1->CNT = 0u;
        gpio_write(PIN_SPK_AMP, 1);
        g_audio_last_hz = hz;
    }
}

static void audio_stop() {
    TIM1->CCR1 = 0u;
    gpio_write(PIN_SPK_AMP, 0);
    g_audio_last_hz = 0;
}

static uint8_t  DISP_MADCTL = 0x40;
static uint32_t DISP_FRMCTR = 0x000603;
static int      DISP_OFFX   = 0;
static int      DISP_OFFY   = 0;
static int      DISP_W      = 160;
static int      DISP_H      = 128;
static uint16_t DISP_XOR16  = 0x0000;

/* Direct polling + async DMA2 Stream 3 (SPI1_TX) for zero-stall LCD blitting */
static volatile uint8_t g_lcd_dma_active = 0;

static void spi1_init() {
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    GPIO_InitTypeDef cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.Mode = GPIO_MODE_AF_PP;
    cfg.Pull = GPIO_NOPULL;
    cfg.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    cfg.Alternate = GPIO_AF5_SPI1;

    cfg.Pin = gpio_mask(PIN_SCK);
    HAL_GPIO_Init(gpio_port(PIN_SCK), &cfg);
    cfg.Pin = gpio_mask(PIN_MISO);
    HAL_GPIO_Init(gpio_port(PIN_MISO), &cfg);
    cfg.Pin = gpio_mask(PIN_MOSI);
    HAL_GPIO_Init(gpio_port(PIN_MOSI), &cfg);

    /* Master, Mode 0, 8-bit, MSB first, software NSS, PCLK2/4 = 21 MHz (<= CONFIG.BIN 22 MHz limit) */
    SPI1->CR1 = 0;
    SPI1->CR2 = 0;
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_BR_0; /* /4 = 21 MHz */
    SPI1->CR1 |= SPI_CR1_SPE;
}

static inline void spi1_tx_byte(uint8_t b) {
    while (!(SPI1->SR & SPI_SR_TXE)) {}
    *(volatile uint8_t *)&SPI1->DR = b;
}

static inline void spi1_wait_done() {
    while (!(SPI1->SR & SPI_SR_TXE)) {}
    while (SPI1->SR & SPI_SR_BSY) {}
}

static void lcd_dma_wait() {
    if (!g_lcd_dma_active) return;
    while (DMA2_Stream3->CR & DMA_SxCR_EN) {}
    spi1_wait_done();
    SPI1->CR2 &= ~SPI_CR2_TXDMAEN;
    gpio_write(PIN_CS, 1);
    g_lcd_dma_active = 0;
}

static void lcd_dma_start(const uint8_t *buf, uint32_t len) {
    DMA2_Stream3->CR = 0;
    while (DMA2_Stream3->CR & DMA_SxCR_EN) {}
    DMA2->LIFCR = DMA_LIFCR_CTCIF3 | DMA_LIFCR_CHTIF3 | DMA_LIFCR_CTEIF3 |
                  DMA_LIFCR_CDMEIF3 | DMA_LIFCR_CFEIF3;
    DMA2_Stream3->PAR  = (uint32_t)&SPI1->DR;
    DMA2_Stream3->M0AR = (uint32_t)buf;
    DMA2_Stream3->NDTR = len;
    DMA2_Stream3->FCR  = 0;
    /* Channel 3 = SPI1_TX, Memory increment, Mem->Periph, 8-bit, Medium priority */
    DMA2_Stream3->CR   = (3u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC |
                         DMA_SxCR_DIR_0 | DMA_SxCR_PL_0;
    g_lcd_dma_active = 1;
    SPI1->CR2 |= SPI_CR2_TXDMAEN;
    DMA2_Stream3->CR |= DMA_SxCR_EN;
}

static inline void spi1_drain_rx() {
    lcd_dma_wait();
    spi1_wait_done();
    while (SPI1->SR & SPI_SR_RXNE) { (void)*(volatile uint8_t *)&SPI1->DR; }
    (void)SPI1->SR;
}

static inline uint8_t spi1_xfer_byte(uint8_t b) {
    while (!(SPI1->SR & SPI_SR_TXE)) {}
    *(volatile uint8_t *)&SPI1->DR = b;
    while (!(SPI1->SR & SPI_SR_RXNE)) {}
    return *(volatile uint8_t *)&SPI1->DR;
}

/* Read-only W25Q128 external SPI flash helpers (shares SPI1 with LCD; CS = PB2) */
static void ext_flash_read_jedec(uint8_t id[3]) {
    gpio_write(PIN_CS, 1);
    spi1_drain_rx();
    /* Release from deep power-down just in case */
    gpio_write(PIN_FLASH_CS, 0);
    spi1_xfer_byte(0xABu);
    gpio_write(PIN_FLASH_CS, 1);
    HAL_Delay(1);

    gpio_write(PIN_FLASH_CS, 0);
    spi1_xfer_byte(0x9Fu);
    id[0] = spi1_xfer_byte(0xFFu);
    id[1] = spi1_xfer_byte(0xFFu);
    id[2] = spi1_xfer_byte(0xFFu);
    gpio_write(PIN_FLASH_CS, 1);
}

static void ext_flash_read(void *ctx, uint32_t addr, uint8_t *buf, uint32_t len) {
    (void)ctx;
    spi1_drain_rx();
    gpio_write(PIN_CS, 1);
    /* Temporarily boost SPI1 to 42 MHz (PCLK2/2) for W25Q128 Fast Read (0x0B, rated up to 104 MHz) */
    SPI1->CR1 &= ~SPI_CR1_SPE;
    SPI1->CR1 &= ~SPI_CR1_BR;
    SPI1->CR1 |= SPI_CR1_SPE;
    gpio_write(PIN_FLASH_CS, 0);
    spi1_xfer_byte(0x0Bu);
    spi1_xfer_byte((uint8_t)(addr >> 16));
    spi1_xfer_byte((uint8_t)(addr >> 8));
    spi1_xfer_byte((uint8_t)(addr & 0xFFu));
    spi1_xfer_byte(0x00u); /* Dummy byte for 0x0B Fast Read */
    for (uint32_t i = 0; i < len; i++) {
        buf[i] = spi1_xfer_byte(0xFFu);
    }
    gpio_write(PIN_FLASH_CS, 1);
    /* Restore 21 MHz (PCLK2/4) for ST7735 LCD */
    spi1_wait_done();
    SPI1->CR1 &= ~SPI_CR1_SPE;
    SPI1->CR1 |= SPI_CR1_BR_0;
    SPI1->CR1 |= SPI_CR1_SPE;
}

static void ext_flash_read_raw(uint32_t addr, uint8_t *buf, uint32_t len) {
    ext_flash_read(NULL, addr, buf, len);
}

static int ext_flash_erase_64k(uint32_t addr) {
    if ((addr & 0xFFFFu) != 0) return -1;
    gpio_write(PIN_CS, 1);
    spi1_drain_rx();

    /* Write Enable (0x06) */
    gpio_write(PIN_FLASH_CS, 0);
    spi1_xfer_byte(0x06u);
    gpio_write(PIN_FLASH_CS, 1);

    /* 64 KB Block Erase (0xD8) */
    gpio_write(PIN_FLASH_CS, 0);
    spi1_xfer_byte(0xD8u);
    spi1_xfer_byte((uint8_t)(addr >> 16));
    spi1_xfer_byte((uint8_t)(addr >> 8));
    spi1_xfer_byte((uint8_t)(addr & 0xFFu));
    gpio_write(PIN_FLASH_CS, 1);

    /* Poll WIP (W25Q128 64 KB erase typ 150ms, max 2000ms) */
    uint32_t t0 = HAL_GetTick();
    while (1) {
        gpio_write(PIN_FLASH_CS, 0);
        spi1_xfer_byte(0x05u);
        uint8_t sr = spi1_xfer_byte(0xFFu);
        gpio_write(PIN_FLASH_CS, 1);
        if (!(sr & 0x01u)) return 0;
        if (HAL_GetTick() - t0 > 3000u) return -2;
    }
}

static int ext_flash_prog_page(uint32_t addr, const uint8_t *buf, uint32_t len) {
    if ((addr & 0xFFu) != 0 || len == 0 || len > 256u) return -1;
    gpio_write(PIN_CS, 1);
    spi1_drain_rx();

    /* Write Enable (0x06) */
    gpio_write(PIN_FLASH_CS, 0);
    spi1_xfer_byte(0x06u);
    gpio_write(PIN_FLASH_CS, 1);

    /* Page Program (0x02) */
    gpio_write(PIN_FLASH_CS, 0);
    spi1_xfer_byte(0x02u);
    spi1_xfer_byte((uint8_t)(addr >> 16));
    spi1_xfer_byte((uint8_t)(addr >> 8));
    spi1_xfer_byte((uint8_t)(addr & 0xFFu));
    for (uint32_t i = 0; i < len; i++) {
        spi1_xfer_byte(buf[i]);
    }
    gpio_write(PIN_FLASH_CS, 1);

    /* Poll WIP (Status Register 1 bit 0) with 100ms timeout */
    uint32_t t0 = HAL_GetTick();
    while (1) {
        gpio_write(PIN_FLASH_CS, 0);
        spi1_xfer_byte(0x05u);
        uint8_t sr = spi1_xfer_byte(0xFFu);
        gpio_write(PIN_FLASH_CS, 1);
        if (!(sr & 0x01u)) return 0;
        if (HAL_GetTick() - t0 > 100u) return -2;
    }
}

static void lcd_cmd(uint8_t cmd, const uint8_t *args, int nargs) {
    lcd_dma_wait();
    gpio_write(PIN_DC, 0);
    gpio_write(PIN_CS, 0);
    spi1_tx_byte(cmd);
    spi1_wait_done();
    if (nargs > 0) {
        gpio_write(PIN_DC, 1);
        for (int i = 0; i < nargs; i++) spi1_tx_byte(args[i]);
        spi1_wait_done();
    }
    gpio_write(PIN_CS, 1);
}

static void lcd_set_window(int x, int y, int w, int h) {
    /* Match MakeCode ST7735.cpp: CASET = Y, RASET = X (column-major with MADCTL=0x40) */
    int x1 = x + DISP_OFFX;
    int x2 = x1 + w - 1;
    int y1 = y + DISP_OFFY;
    int y2 = y1 + h - 1;
    uint8_t ca[4] = {(uint8_t)(y1 >> 8), (uint8_t)y1, (uint8_t)(y2 >> 8), (uint8_t)y2};
    uint8_t ra[4] = {(uint8_t)(x1 >> 8), (uint8_t)x1, (uint8_t)(x2 >> 8), (uint8_t)x2};
    lcd_cmd(0x2A, ca, 4); /* CASET */
    lcd_cmd(0x2B, ra, 4); /* RASET */
}

static void lcd_fill_rect(int x, int y, int w, int h, uint16_t color565) {
    color565 ^= DISP_XOR16;
    uint8_t hi = (uint8_t)(color565 >> 8);
    uint8_t lo = (uint8_t)(color565 & 0xFFu);
    lcd_set_window(x, y, w, h);
    gpio_write(PIN_DC, 0);
    gpio_write(PIN_CS, 0);
    spi1_tx_byte(0x2C); /* RAMWR */
    spi1_wait_done();
    gpio_write(PIN_DC, 1);
    int total = w * h;
    for (int i = 0; i < total; i++) {
        spi1_tx_byte(hi);
        spi1_tx_byte(lo);
    }
    spi1_wait_done();
    gpio_write(PIN_CS, 1);
}

static void lcd_init() {
    gpio_init_out(PIN_CS, 1);
    gpio_init_out(PIN_DC, 1);
    gpio_init_out(PIN_RST, 1);
    gpio_init_out(PIN_BL, BL_ON ? 0 : 1);

    spi1_init();
    /* Prime SPI clock line before reset */
    spi1_tx_byte(0x00);
    spi1_wait_done();

    /* Hardware reset */
    gpio_write(PIN_RST, 0);
    HAL_Delay(20);
    gpio_write(PIN_RST, 1);
    HAL_Delay(50);

    /* ST7735 init in universal 16-bit RGB565 mode (COLMOD = 0x05) */
    lcd_cmd(0x01, NULL, 0); /* SWRESET */
    HAL_Delay(120);
    lcd_cmd(0x11, NULL, 0); /* SLPOUT */
    HAL_Delay(120);

    uint8_t frm[3] = {
        (uint8_t)((DISP_FRMCTR >> 16) & 0xFFu),
        (uint8_t)((DISP_FRMCTR >> 8) & 0xFFu),
        (uint8_t)(DISP_FRMCTR & 0xFFu)
    };
    lcd_cmd(0xB1, frm, 3); /* FRMCTR1 */
    lcd_cmd(0x20, NULL, 0); /* INVOFF */

    uint8_t colmod = 0x05; /* 16-bit RGB565 */
    lcd_cmd(0x3A, &colmod, 1);
    lcd_cmd(0x36, &DISP_MADCTL, 1); /* MADCTL */

    lcd_cmd(0x13, NULL, 0); /* NORON */
    HAL_Delay(10);
    lcd_cmd(0x29, NULL, 0); /* DISPON */
    HAL_Delay(10);

    /* Clear entire 160x128 screen to pure OLED black, then turn PWM backlight ON */
    lcd_fill_rect(0, 0, DISP_W, DISP_H, 0x0000u);
    backlight_init();
}

/* ============================================================================
 * Arduboy 128x64 Framebuffer Blitter & Built-in Launcher Menu
 * ============================================================================ */

static ArduboyCPU cpu;
static uint8_t prev_fb[1024];
static uint8_t g_orig_eeprom[1024]; /* Snapshot at game start to save only dirty EEPROMs */
static uint16_t menu_fb[128 * 64]; /* Column-major: menu_fb[x * 64 + y] */

/* Global 381-game FX cart state loaded from W25Q128 16MB external SPI flash */
static FxStoreMap      g_fx_map;
static FXGameEntry     g_fx_games[400];
static FXCategoryEntry g_fx_cats[32];
static uint32_t        g_fx_game_count = 0;
static uint32_t        g_fx_cat_count  = 0;
static uint8_t         g_standalone_mode = 0; /* 1 = ABFXGAME standalone mode, 0 = ABFXCART */
static uint8_t         g_game_flash[32768] __attribute__((aligned(4)));

/* Shared 128 KB SRAM pool: used as AVR->ARM JIT code cache during gameplay,
 * and as the 64 KB USB receive buffer during USB UPLOAD (mutually exclusive!). */
static union {
    AvrJitState jit;
    uint8_t     upload_buf[FX_STORE_CHUNK_MAX];
} g_pool __attribute__((aligned(4)));

static void avr_jit_run_wrapper(ArduboyCPU *c, uint32_t max_cycles) {
    avr_jit_run(c, &g_pool.jit, max_cycles);
}

static uint32_t fx_live_read_cb(void *ctx, uint32_t addr, uint8_t *dst, uint32_t len) {
    return fx_store_read((const FxStoreMap *)ctx, ext_flash_read_raw, addr, dst, len);
}

static uint32_t fx_standalone_read_cb(void *ctx, uint32_t addr, uint8_t *dst, uint32_t len) {
    const FxStandaloneGame *sg = (const FxStandaloneGame *)ctx;
    if (!sg || sg->data_bytes == 0) return 0;
    uint32_t rel = (addr >= sg->fx_orig_base) ? (addr - sg->fx_orig_base) : addr;
    if (rel >= sg->data_bytes) return 0;
    uint32_t data_off = 1024u + (uint32_t)sg->prog_bytes + rel;
    return fx_game_read(sg, ext_flash_read_raw, data_off, dst, len);
}

static const uint8_t FONT_5X7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */
    {0x00,0x00,0x5F,0x00,0x00}, /* '!' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* '0' */
    {0x00,0x42,0x7F,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2' */
    {0x21,0x41,0x45,0x4B,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* '4' */
    {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* '6' */
    {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8' */
    {0x06,0x49,0x49,0x29,0x1E}, /* '9' */
    {0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 'B' */
    {0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */
    {0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7F,0x09,0x09,0x09,0x01}, /* 'F' */
    {0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */
    {0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 'J' */
    {0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 'L' */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */
    {0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 'P' */
    {0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 'R' */
    {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 'T' */
    {0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */
    {0x3F,0x40,0x38,0x40,0x3F}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X' */
    {0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 'Z' */
    {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x41,0x22,0x14,0x08}, /* '>' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.' */
};

static const uint8_t *glyph_for(char c) {
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (c >= '0' && c <= '9') return FONT_5X7[2 + (c - '0')];
    if (c >= 'A' && c <= 'Z') return FONT_5X7[12 + (c - 'A')];
    if (c == '-' || c == '_') return FONT_5X7[38];
    if (c == '>') return FONT_5X7[39];
    if (c == '.') return FONT_5X7[40];
    if (c == '!') return FONT_5X7[1];
    return FONT_5X7[0];
}

static void menu_draw_text(int x, int y, const char *s, uint16_t color) {
    while (*s && x < 123) {
        const uint8_t *g = glyph_for(*s++);
        for (int col = 0; col < 5; col++) {
            uint8_t bits = g[col];
            for (int row = 0; row < 7; row++) {
                if (bits & (1u << row)) {
                    int px = x + col, py = y + row;
                    if (px >= 0 && px < 128 && py >= 0 && py < 64) {
                        menu_fb[px * 64 + py] = color;
                    }
                }
            }
        }
        x += 6;
    }
}

static void lcd_blit_menu(int pad_x, int pad_y) {
    lcd_set_window(pad_x, pad_y, 128, 64);
    gpio_write(PIN_DC, 0);
    gpio_write(PIN_CS, 0);
    spi1_tx_byte(0x2C);
    spi1_wait_done();
    gpio_write(PIN_DC, 1);
    for (int i = 0; i < 128 * 64; i++) {
        uint16_t c = menu_fb[i] ^ DISP_XOR16;
        spi1_tx_byte((uint8_t)(c >> 8));
        spi1_tx_byte((uint8_t)(c & 0xFFu));
    }
    spi1_wait_done();
    gpio_write(PIN_CS, 1);
}

/* Stream 128x64 monochrome SSD1306 buffer scaled 1.25x -> 160x80 (exact 4:5 pixel-art area filter)
 * Eliminates both nearest-neighbor pixel warping and blurry bilinear smearing! */
static void lcd_blit_1bit_160x80(const uint8_t *fb128x64, uint8_t inv, uint8_t sl) {
    /* 17-level (0..16) high-contrast S-curve OLED LUT: snaps near-black/white for crisp edges */
    static const uint8_t GRAY_LUT[17] = {
          0,   0,   0,   8,  24,  48,  76, 108,
        136, 168, 198, 224, 244, 255, 255, 255, 255
    };
    uint8_t lut_hi[17], lut_lo[17];
    for (int i = 0; i < 17; i++) {
        uint8_t g = GRAY_LUT[i];
        uint16_t c = (uint16_t)(((uint16_t)(g >> 3) << 11) |
                                ((uint16_t)(g >> 2) << 5) |
                                 (uint16_t)(g >> 3));
        c ^= DISP_XOR16;
        lut_hi[i] = (uint8_t)(c >> 8);
        lut_lo[i] = (uint8_t)(c & 0xFFu);
    }

    int y0 = (DISP_H > 80) ? ((DISP_H - 80) / 2) : 0;
    lcd_set_window(0, y0, 160, 80);
    gpio_write(PIN_DC, 0);
    gpio_write(PIN_CS, 0);
    spi1_tx_byte(0x2C);
    spi1_wait_done();
    gpio_write(PIN_DC, 1);

    /* Process 32 groups of 4 source columns -> 5 destination columns (128 -> 160) */
    for (int gx = 0; gx < 32; gx++) {
        uint64_t cols[4];
        for (int k = 0; k < 4; k++) {
            int sx = gx * 4 + k;
            uint32_t lo = (uint32_t)(fb128x64[0 * 128 + sx] ^ inv)
                        | ((uint32_t)(fb128x64[1 * 128 + sx] ^ inv) << 8)
                        | ((uint32_t)(fb128x64[2 * 128 + sx] ^ inv) << 16)
                        | ((uint32_t)(fb128x64[3 * 128 + sx] ^ inv) << 24);
            uint32_t hi = (uint32_t)(fb128x64[4 * 128 + sx] ^ inv)
                        | ((uint32_t)(fb128x64[5 * 128 + sx] ^ inv) << 8)
                        | ((uint32_t)(fb128x64[6 * 128 + sx] ^ inv) << 16)
                        | ((uint32_t)(fb128x64[7 * 128 + sx] ^ inv) << 24);
            uint64_t full = (uint64_t)lo | ((uint64_t)hi << 32);
            if (sl) full = (full >> sl) | (full << (64u - sl));
            cols[k] = full;
        }

        /* 5 output columns: [4:0 c0], [1:3 c0,c1], [2:2 c1,c2], [3:1 c2,c3], [4:0 c3] */
        static const uint8_t CA[5] = { 0, 0, 1, 2, 3 };
        static const uint8_t CB[5] = { 0, 1, 2, 3, 3 };
        static const uint8_t WA[5] = { 4, 1, 2, 3, 4 };
        static const uint8_t WB[5] = { 0, 3, 2, 1, 0 };

        for (int dx = 0; dx < 5; dx++) {
            uint64_t a = cols[CA[dx]];
            uint64_t b = cols[CB[dx]];
            uint32_t wa = WA[dx];
            uint32_t wb = WB[dx];

            /* 16 groups of 4 source rows -> 5 destination rows (64 -> 80) */
            for (int gy = 0; gy < 16; gy++) {
                uint32_t m0 = (uint32_t)(a & 0xFu);
                uint32_t m1 = (uint32_t)(b & 0xFu);
                a >>= 4;
                b >>= 4;

                uint32_t h0 = ((m0 & 1u) ? wa : 0u) + ((m1 & 1u) ? wb : 0u);
                uint32_t h1 = ((m0 & 2u) ? wa : 0u) + ((m1 & 2u) ? wb : 0u);
                uint32_t h2 = ((m0 & 4u) ? wa : 0u) + ((m1 & 4u) ? wb : 0u);
                uint32_t h3 = ((m0 & 8u) ? wa : 0u) + ((m1 & 8u) ? wb : 0u);

                uint32_t v0 = h0 << 2;
                uint32_t v1 = h0 + h1 * 3u;
                uint32_t v2 = (h1 + h2) << 1;
                uint32_t v3 = h2 * 3u + h3;
                uint32_t v4 = h3 << 2;

                spi1_tx_byte(lut_hi[v0]); spi1_tx_byte(lut_lo[v0]);
                spi1_tx_byte(lut_hi[v1]); spi1_tx_byte(lut_lo[v1]);
                spi1_tx_byte(lut_hi[v2]); spi1_tx_byte(lut_lo[v2]);
                spi1_tx_byte(lut_hi[v3]); spi1_tx_byte(lut_lo[v3]);
                spi1_tx_byte(lut_hi[v4]); spi1_tx_byte(lut_lo[v4]);
            }
        }
    }
    spi1_wait_done();
    gpio_write(PIN_CS, 1);
}

static void lcd_blit_ssd1306(const ArduboyCPU *c, int pad_x, int pad_y) {
    if (g_scale_full && c->oled.display_on && !c->oled.all_on) {
        lcd_blit_1bit_160x80(c->fb_display, c->oled.invert ? 0xFFu : 0x00u, c->oled.start_line & 63u);
        return;
    }
    /* Wait for any previous frame's DMA before touching menu_fb or SPI1 */
    lcd_dma_wait();

    uint16_t fg = (uint16_t)(0xFFFFu ^ DISP_XOR16);
    uint16_t bg = (uint16_t)(0x0000u ^ DISP_XOR16);
    /* Pre-byteswap to big-endian RGB565 so DMA2 streams bytes directly to 8-bit SPI1 */
    uint16_t fg_be = (uint16_t)((fg >> 8) | (fg << 8));
    uint16_t bg_be = (uint16_t)((bg >> 8) | (bg << 8));

    if (!c->oled.display_on || c->oled.all_on) {
        uint16_t fill = c->oled.display_on ? fg_be : bg_be;
        for (int i = 0; i < 128 * 64; i++) menu_fb[i] = fill;
    } else {
        uint8_t inv = c->oled.invert ? 0xFFu : 0x00u;
        uint8_t sl = c->oled.start_line & 63u;
        uint16_t *dst = menu_fb;
        if (sl == 0) {
            for (int x = 0; x < 128; x++) {
                for (int page = 0; page < 8; page++) {
                    uint8_t b = c->fb_display[page * 128 + x] ^ inv;
                    dst[0] = (b & 0x01u) ? fg_be : bg_be;
                    dst[1] = (b & 0x02u) ? fg_be : bg_be;
                    dst[2] = (b & 0x04u) ? fg_be : bg_be;
                    dst[3] = (b & 0x08u) ? fg_be : bg_be;
                    dst[4] = (b & 0x10u) ? fg_be : bg_be;
                    dst[5] = (b & 0x20u) ? fg_be : bg_be;
                    dst[6] = (b & 0x40u) ? fg_be : bg_be;
                    dst[7] = (b & 0x80u) ? fg_be : bg_be;
                    dst += 8;
                }
            }
        } else {
            for (int x = 0; x < 128; x++) {
                for (int y = 0; y < 64; y++) {
                    int sy = (y + sl) & 63;
                    uint8_t b = c->fb_display[(sy >> 3) * 128 + x] ^ inv;
                    *dst++ = (b & (1u << (sy & 7))) ? fg_be : bg_be;
                }
            }
        }
    }

    lcd_set_window(pad_x, pad_y, 128, 64);
    gpio_write(PIN_DC, 0);
    gpio_write(PIN_CS, 0);
    spi1_tx_byte(0x2C);
    spi1_wait_done();
    gpio_write(PIN_DC, 1);
    /* Launch async DMA2 Stream 3 transfer: CPU immediately resumes next AVR frame! */
    lcd_dma_start((const uint8_t *)menu_fb, 128u * 64u * 2u);
}

static uint8_t read_buttons_raw() {
    uint8_t m = 0;
    if (gpio_read(PIN_UP) == 0)    m |= AB_BTN_UP;
    if (gpio_read(PIN_DOWN) == 0)  m |= AB_BTN_DOWN;
    if (gpio_read(PIN_LEFT) == 0)  m |= AB_BTN_LEFT;
    if (gpio_read(PIN_RIGHT) == 0) m |= AB_BTN_RIGHT;
    if (gpio_read(PIN_A) == 0)     m |= AB_BTN_A;
    if (gpio_read(PIN_B) == 0)     m |= AB_BTN_B;
    return m;
}

/* Simple 2-read glitch filter to eliminate mechanical switch bounce */
static uint8_t read_buttons() {
    static uint8_t stable = 0;
    static uint8_t last_raw = 0;
    uint8_t raw = read_buttons_raw();
    uint8_t changed = raw ^ last_raw;
    stable = (uint8_t)((stable & changed) | (raw & ~changed));
    last_raw = raw;
    return stable;
}

static void menu_fill_rect(int x, int y, int w, int h, uint16_t color) {
    for (int cx = x; cx < x + w; cx++) {
        if (cx < 0 || cx >= 128) continue;
        for (int cy = y; cy < y + h; cy++) {
            if (cy < 0 || cy >= 64) continue;
            menu_fb[cx * 64 + cy] = color;
        }
    }
}

static void draw_uint(int x, int y, uint32_t v, uint16_t color) {
    char buf[12];
    int i = 0;
    if (v == 0) buf[i++] = '0';
    else {
        char tmp[12]; int t = 0;
        while (v > 0 && t < 10) { tmp[t++] = (char)('0' + (v % 10u)); v /= 10u; }
        while (t > 0) buf[i++] = tmp[--t];
    }
    buf[i] = '\0';
    menu_draw_text(x, y, buf, color);
}

/* Interactive Hardware Self-Test: verifies all 7 buttons, bounce, LEDs, and SysTick 1s clock */
static void run_self_test(int pad_x, int pad_y) {
    uint32_t t_start = HAL_GetTick();
    uint32_t presses = 0;
    uint8_t prev = 0;
    uint32_t menu_hold = 0;
    uint32_t frame_cnt = 0;
    uint32_t fps = 0;
    uint32_t fps_t0 = t_start;

    while (1) {
        uint8_t b = read_buttons_raw();
        int m = (gpio_read(PIN_MENU) == 0) ? 1 : 0;
        uint8_t rising = (uint8_t)(b & ~prev);
        if (rising) presses++;
        prev = b;

        if (m) {
            if (++menu_hold >= 30) { /* Hold MENU ~0.5s to return to launcher */
                HAL_Delay(150);
                return;
            }
        } else {
            menu_hold = 0;
        }

        uint32_t now = HAL_GetTick();
        frame_cnt++;
        if (now - fps_t0 >= 1000u) {
            fps = frame_cnt;
            frame_cnt = 0;
            fps_t0 = now;
        }

        memset(menu_fb, 0, sizeof(menu_fb));
        menu_draw_text(4, 2, "SELF TEST", 0x351Fu);
        menu_draw_text(74, 2, "S", 0x8410u);
        draw_uint(82, 2, (now - t_start) / 1000u, 0xFFFFu);

        /* Visual D-Pad on left */
        menu_fill_rect(22, 16, 14, 12, (b & AB_BTN_UP)    ? 0x07E0u : 0x2104u);
        menu_draw_text(26, 18, "U", 0xFFFFu);
        menu_fill_rect(22, 42, 14, 12, (b & AB_BTN_DOWN)  ? 0x07E0u : 0x2104u);
        menu_draw_text(26, 44, "D", 0xFFFFu);
        menu_fill_rect(6,  29, 14, 12, (b & AB_BTN_LEFT)  ? 0x07E0u : 0x2104u);
        menu_draw_text(10, 31, "L", 0xFFFFu);
        menu_fill_rect(38, 29, 14, 12, (b & AB_BTN_RIGHT) ? 0x07E0u : 0x2104u);
        menu_draw_text(42, 31, "R", 0xFFFFu);

        /* A, B, MENU on right */
        menu_fill_rect(76, 20, 18, 14, (b & AB_BTN_A) ? 0x07E0u : 0x2104u);
        menu_draw_text(82, 23, "A", 0xFFFFu);
        menu_fill_rect(100, 20, 18, 14, (b & AB_BTN_B) ? 0x07E0u : 0x2104u);
        menu_draw_text(106, 23, "B", 0xFFFFu);
        menu_fill_rect(76, 38, 42, 12, m ? 0xF800u : 0x2104u);
        menu_draw_text(84, 40, "MENU", 0xFFFFu);

        /* Footer: press count & FPS */
        menu_draw_text(4, 56, "P", 0x8410u);
        draw_uint(12, 56, presses, 0xFFE0u);
        menu_draw_text(64, 56, "FPS", 0x8410u);
        draw_uint(86, 56, fps, 0x07E0u);

        gpio_write(PIN_LEDR, (b & AB_BTN_A) ? 1 : 0);
        gpio_write(PIN_LEDB, (b & AB_BTN_B) ? 1 : 0);

        lcd_blit_menu(pad_x, pad_y);
        HAL_Delay(16);
    }
}

static void draw_hex8(int x, int y, uint8_t v, uint16_t color) {
    static const char HEX[] = "0123456789ABCDEF";
    char s[3] = { HEX[(v >> 4) & 0xFu], HEX[v & 0xFu], '\0' };
    menu_draw_text(x, y, s, color);
}

/* Helper: scan Arduboy FX categories & 381 games directly from our safe FxStoreMap on W25Q128 */
static uint32_t fx_scan_store_catalog(const FxStoreMap *m,
                                      FXGameEntry *games, uint32_t max_games,
                                      FXCategoryEntry *cats, uint32_t max_cats,
                                      uint32_t *out_cat_count) {
    uint8_t h[256];
    uint32_t page = 0;
    uint32_t gcount = 0;
    uint32_t ccount = 0;
    uint32_t guard = 0;
    while ((page + 1u) * 256u <= m->fx_total_size && guard++ < 512u) {
        if (fx_store_read(m, ext_flash_read_raw, page * 256u, h, 256u) != 256u) break;
        if (memcmp(h, "ARDUBOY", 7) != 0) break;
        uint8_t cat = h[7];
        uint16_t next_p = fat_be16(h + 10);
        uint16_t prog_bytes = (uint16_t)h[14] * 128u;
        uint16_t prog_p = fat_be16(h + 15);
        uint16_t data_p = fat_be16(h + 17);
        if (cat > 0 && prog_bytes == 0) {
            /* Category header with its own 128x64 cover bitmap at (page + 1) * 256 */
            if (cats && ccount < max_cats) {
                FXCategoryEntry *c = &cats[ccount++];
                c->header_page = (uint16_t)page;
                c->first_game_idx = (uint16_t)gcount;
                c->game_count = 0;
                c->category = cat;
                int ti = 0;
                for (int k = 57; k < 256 && ti < (int)sizeof(c->title) - 1; k++) {
                    if (h[k] == 0) break;
                    c->title[ti++] = (h[k] >= 32 && h[k] < 127) ? (char)h[k] : ' ';
                }
                c->title[ti] = '\0';
            }
        } else if (cat > 0 && prog_bytes > 0 && gcount < max_games) {
            FXGameEntry *g = &games[gcount++];
            g->header_page = (uint16_t)page;
            g->prog_page = prog_p;
            g->data_page = data_p;
            g->prog_bytes = prog_bytes;
            g->category = cat;
            int ti = 0;
            for (int k = 57; k < 256 && ti < (int)sizeof(g->title) - 1; k++) {
                if (h[k] == 0) break;
                g->title[ti++] = (h[k] >= 32 && h[k] < 127) ? (char)h[k] : ' ';
            }
            g->title[ti] = '\0';
            if (cats && ccount > 0 && cats[ccount - 1u].category == cat) {
                cats[ccount - 1u].game_count++;
            }
        }
        if (next_p == 0xFFFFu || next_p == 0u || next_p == page) break;
        page = next_p;
    }
    if (out_cat_count) *out_cat_count = ccount;
    return gcount;
}

/* Rebuild launcher catalog: prefers standalone ABFXGAME entries if installed, else ABFXCART */
static void fx_rebuild_catalog() {
    if (g_fx_map.game_count > 0) {
        g_standalone_mode = 1;
        uint32_t gcount = 0;
        uint32_t ccount = 0;
        for (uint32_t ci = 0; ci < FX_BUILTIN_CAT_COUNT && ccount < 32u; ci++) {
            uint8_t cat_id = FX_BUILTIN_CATS[ci].category;
            uint32_t first = gcount;
            for (uint16_t gi = 0; gi < g_fx_map.game_count && gcount < 400u; gi++) {
                const FxStandaloneGame *sg = &g_fx_map.games[gi];
                if (sg->parts_found < sg->part_cnt) continue;
                uint8_t gcat = (sg->category >= 1u && sg->category <= FX_BUILTIN_CAT_COUNT) ? sg->category : 1u;
                if (gcat != cat_id) continue;
                FXGameEntry *ge = &g_fx_games[gcount++];
                ge->header_page = gi; /* Index into g_fx_map.games[] */
                ge->prog_page   = sg->orig_prog_page ? sg->orig_prog_page : (uint16_t)(sg->game_id & 0xFFFFu);
                ge->data_page   = 0xFFFFu;
                ge->prog_bytes  = sg->prog_bytes;
                ge->category    = gcat;
                int k = 0;
                while (sg->title[k] && k < (int)sizeof(ge->title) - 1) { ge->title[k] = sg->title[k]; k++; }
                ge->title[k] = '\0';
            }
            if (gcount > first) {
                FXCategoryEntry *ce = &g_fx_cats[ccount++];
                ce->header_page    = (uint16_t)ci; /* Index into FX_BUILTIN_CATS[] */
                ce->first_game_idx = (uint16_t)first;
                ce->game_count     = (uint16_t)(gcount - first);
                ce->category       = cat_id;
                int k = 0;
                while (FX_BUILTIN_CATS[ci].title[k] && k < (int)sizeof(ce->title) - 1) {
                    ce->title[k] = FX_BUILTIN_CATS[ci].title[k];
                    k++;
                }
                ce->title[k] = '\0';
            }
        }
        g_fx_game_count = gcount;
        g_fx_cat_count  = ccount;
    } else if (g_fx_map.fx_blocks > 0) {
        g_standalone_mode = 0;
        g_fx_game_count = fx_scan_store_catalog(&g_fx_map, g_fx_games, 400, g_fx_cats, 32, &g_fx_cat_count);
    } else {
        g_standalone_mode = 0;
        g_fx_game_count = 0;
        g_fx_cat_count  = 0;
    }
}

static int usb_read_exact(UsbCdcData &cdc, uint8_t *dst, uint32_t len, uint32_t timeout_ms) {
    uint32_t got = 0;
    uint32_t t0 = HAL_GetTick();
    while (got < len) {
        int b = cdc.read_byte();
        if (b >= 0) {
            dst[got++] = (uint8_t)b;
            t0 = HAL_GetTick();
        } else {
            if (gpio_read(PIN_MENU) == 0) return -2;
            if (HAL_GetTick() - t0 > timeout_ms) return -1;
        }
    }
    return 0;
}

/* Safe USB CDC FX Cart Uploader & 16MB FTL Inspector (never erases blocks or touches Xtron games) */
static void run_flash_inspector(int pad_x, int pad_y) {
    FxStoreMap &fx_map = g_fx_map;
    FXGameEntry *fx_games = g_fx_games;
    uint8_t *upload_buf = g_pool.upload_buf;
    static CodalUSB usb;
    static UsbCdcControl cdc_ctrl;
    static UsbCdcData cdc_data;
    static int usb_started = 0;

    if (!usb_started) {
        /* Cleanly reset USB OTG FS peripheral from bootloader state so host sees a fresh connect */
        __HAL_RCC_USB_OTG_FS_CLK_ENABLE();
        __HAL_RCC_USB_OTG_FS_FORCE_RESET();
        HAL_Delay(10);
        __HAL_RCC_USB_OTG_FS_RELEASE_RESET();
        HAL_Delay(10);

        usb.deviceDescriptor = &cdc_device_desc;
        usb.stringDescriptors = cdc_strings;
        usb.numStringDescriptors = 3;
        usb.add(cdc_ctrl);
        usb.add(cdc_data);
        usb.start();
        usb_started = 1;
    }

    uint8_t id[3] = {0, 0, 0};
    ext_flash_read_jedec(id);
    fx_store_scan(&fx_map, ext_flash_read_raw);
    fx_rebuild_catalog();
    uint32_t n_games = g_fx_game_count;

    uint32_t scroll = 0;
    uint32_t last_chunk = 0;
    uint32_t total_chunks = 0;
    int last_err = 0;
    int ui_dirty = 1;
    const char *status_str = "USB READY";
    uint8_t prev = read_buttons_raw();

    while (1) {
        if (gpio_read(PIN_MENU) == 0) {
            HAL_Delay(150);
            return;
        }

        /* Handle incoming USB CDC commands from tools/upload_fx_cart.py */
        int cmd = cdc_data.read_byte();
        if (cmd == 'I') {
            fx_store_scan(&fx_map, ext_flash_read_raw);
            uint8_t resp[20];
            resp[0] = 'O'; resp[1] = 'K';
            resp[2] = id[0]; resp[3] = id[1]; resp[4] = id[2]; resp[5] = 0;
            resp[6]  = (uint8_t)(fx_map.valid_ftl_blocks & 0xFFu);
            resp[7]  = (uint8_t)(fx_map.valid_ftl_blocks >> 8);
            uint16_t avail = (uint16_t)(fx_map.free_blocks + fx_map.reclaimable_blocks);
            resp[8]  = (uint8_t)(avail & 0xFFu);
            resp[9]  = (uint8_t)(avail >> 8);
            resp[10] = (uint8_t)(fx_map.fx_blocks & 0xFFu);
            resp[11] = (uint8_t)(fx_map.fx_blocks >> 8);
            resp[12] = (uint8_t)(fx_map.xtron_blocks & 0xFFu);
            resp[13] = (uint8_t)(fx_map.xtron_blocks >> 8);
            resp[14] = (uint8_t)(fx_map.spare_blocks & 0xFFu);
            resp[15] = (uint8_t)(fx_map.spare_blocks >> 8);
            resp[16] = (uint8_t)(fx_map.fx_total_size & 0xFFu);
            resp[17] = (uint8_t)((fx_map.fx_total_size >> 8) & 0xFFu);
            resp[18] = (uint8_t)((fx_map.fx_total_size >> 16) & 0xFFu);
            resp[19] = (uint8_t)((fx_map.fx_total_size >> 24) & 0xFFu);
            cdc_data.write_bytes(resp, 20);
            status_str = "INFO SENT";
            ui_dirty = 1;
        } else if (cmd == 'W') {
            uint8_t hdr[14];
            if (usb_read_exact(cdc_data, hdr, 14, 3000u) == 0) {
                uint16_t cidx = fx_le16(hdr + 0);
                uint32_t tsz  = fx_le32(hdr + 2);
                uint32_t clen = fx_le32(hdr + 6);
                uint32_t crc  = fx_le32(hdr + 10);
                total_chunks = (tsz + FX_STORE_CHUNK_MAX - 1u) / FX_STORE_CHUNK_MAX;
                last_chunk = cidx + 1u;
                /* Ack header so host starts sending 2 KB paced sub-packets */
                uint8_t ack = 'A';
                cdc_data.write_bytes(&ack, 1);
                int rx_ok = (clen <= FX_STORE_CHUNK_MAX) ? 1 : 0;
                uint32_t got = 0;
                while (rx_ok && got < clen) {
                    uint32_t sub = clen - got;
                    if (sub > 2048u) sub = 2048u;
                    if (usb_read_exact(cdc_data, upload_buf + got, sub, 5000u) != 0) {
                        rx_ok = 0;
                        break;
                    }
                    got += sub;
                    cdc_data.write_bytes(&ack, 1);
                }
                if (rx_ok) {
                    uint16_t phys = 0xFFFFu;
                    int rc = fx_store_write_chunk(&fx_map, ext_flash_read_raw, ext_flash_prog_page,
                                                  ext_flash_erase_64k, cidx, tsz, upload_buf, clen, crc, &phys);
                    if (rc == 0) {
                        uint8_t resp[4] = { 'O', 'K', (uint8_t)(phys & 0xFFu), (uint8_t)(phys >> 8) };
                        cdc_data.write_bytes(resp, 4);
                        status_str = "WRITING";
                        last_err = 0;
                    } else {
                        uint8_t resp[4] = { 'E', 'R', (uint8_t)((-rc) & 0xFFu), 0 };
                        cdc_data.write_bytes(resp, 4);
                        status_str = "WRITE ERR";
                        last_err = -rc;
                    }
                } else {
                    uint8_t resp[4] = { 'E', 'R', 99u, 0 };
                    cdc_data.write_bytes(resp, 4);
                    status_str = "USB TIMEOUT";
                    last_err = 99;
                }
                ui_dirty = 1;
            }
        } else if (cmd == 'V') {
            fx_store_scan(&fx_map, ext_flash_read_raw);
            fx_rebuild_catalog();
            n_games = g_fx_game_count;
            uint16_t used_ab = (uint16_t)(fx_map.fx_blocks + fx_map.game_blocks);
            uint8_t resp[6] = {
                'O', 'K',
                (uint8_t)(used_ab & 0xFFu), (uint8_t)(used_ab >> 8),
                (uint8_t)(n_games & 0xFFu), (uint8_t)(n_games >> 8)
            };
            cdc_data.write_bytes(resp, 6);
            status_str = "VERIFIED!";
            total_chunks = 0;
            ui_dirty = 1;
        } else if (cmd == 'C') {
            /* Safely reclaim all legacy ABFXCART blocks (preserves Xtron + ABFXSAVE + ABFXGAME) */
            status_str = "CLEARING CART";
            uint32_t freed = fx_store_clear_cart(&fx_map, ext_flash_read_raw,
                                                 ext_flash_prog_page, ext_flash_erase_64k);
            fx_rebuild_catalog();
            n_games = g_fx_game_count;
            uint8_t resp[4] = { 'O', 'K', (uint8_t)(freed & 0xFFu), (uint8_t)(freed >> 8) };
            cdc_data.write_bytes(resp, 4);
            status_str = "CART CLEARED";
            ui_dirty = 1;
        } else if (cmd == 'L') {
            /* List installed standalone ABFXGAME entries */
            fx_store_scan(&fx_map, ext_flash_read_raw);
            uint16_t cnt = fx_map.game_count;
            uint8_t hdr[4] = { 'O', 'K', (uint8_t)(cnt & 0xFFu), (uint8_t)(cnt >> 8) };
            cdc_data.write_bytes(hdr, 4);
            for (uint16_t gi = 0; gi < cnt; gi++) {
                const FxStandaloneGame *sg = &fx_map.games[gi];
                uint8_t rec[32];
                memset(rec, 0, sizeof(rec));
                rec[0] = (uint8_t)(sg->game_id & 0xFFu);
                rec[1] = (uint8_t)((sg->game_id >> 8) & 0xFFu);
                rec[2] = (uint8_t)((sg->game_id >> 16) & 0xFFu);
                rec[3] = (uint8_t)((sg->game_id >> 24) & 0xFFu);
                rec[4] = sg->category;
                rec[5] = sg->part_cnt;
                rec[6] = (uint8_t)(sg->prog_bytes & 0xFFu);
                rec[7] = (uint8_t)(sg->prog_bytes >> 8);
                memcpy(rec + 8, sg->title, 24);
                cdc_data.write_bytes(rec, 32);
            }
            status_str = "LIST SENT";
            ui_dirty = 1;
        } else if (cmd == 'D') {
            /* Delete one standalone ABFXGAME by 32-bit game_id */
            uint8_t idb[4];
            if (usb_read_exact(cdc_data, idb, 4, 3000u) == 0) {
                uint32_t gid = fx_le32(idb);
                uint32_t freed = fx_store_delete_game(&fx_map, gid, ext_flash_read_raw,
                                                      ext_flash_prog_page, ext_flash_erase_64k);
                fx_rebuild_catalog();
                n_games = g_fx_game_count;
                uint8_t resp[4] = { 'O', 'K', (uint8_t)(freed & 0xFFu), (uint8_t)(freed >> 8) };
                cdc_data.write_bytes(resp, 4);
                status_str = "DELETED";
                ui_dirty = 1;
            }
        } else if (cmd == 'G') {
            /* Write one 64 KB part of a standalone ABFXGAME */
            FxGamePartHeader gh;
            if (usb_read_exact(cdc_data, (uint8_t *)&gh, sizeof(gh), 3000u) == 0) {
                total_chunks = gh.part_cnt;
                last_chunk   = (uint32_t)gh.part_idx + 1u;
                uint8_t ack = 'A';
                cdc_data.write_bytes(&ack, 1);
                int rx_ok = (gh.payload_len <= FX_STORE_CHUNK_MAX) ? 1 : 0;
                uint32_t got = 0;
                while (rx_ok && got < gh.payload_len) {
                    uint32_t sub = gh.payload_len - got;
                    if (sub > 2048u) sub = 2048u;
                    if (usb_read_exact(cdc_data, upload_buf + got, sub, 5000u) != 0) {
                        rx_ok = 0;
                        break;
                    }
                    got += sub;
                    cdc_data.write_bytes(&ack, 1);
                }
                if (rx_ok) {
                    uint16_t phys = 0xFFFFu;
                    int rc = fx_store_write_game_part(&fx_map, ext_flash_read_raw, ext_flash_prog_page,
                                                      ext_flash_erase_64k, &gh, upload_buf, &phys);
                    if (rc == 0) {
                        uint8_t resp[4] = { 'O', 'K', (uint8_t)(phys & 0xFFu), (uint8_t)(phys >> 8) };
                        cdc_data.write_bytes(resp, 4);
                        status_str = "INSTALLED";
                        last_err = 0;
                    } else {
                        uint8_t resp[4] = { 'E', 'R', (uint8_t)((-rc) & 0xFFu), 0 };
                        cdc_data.write_bytes(resp, 4);
                        status_str = "WRITE ERR";
                        last_err = -rc;
                    }
                } else {
                    uint8_t resp[4] = { 'E', 'R', 99u, 0 };
                    cdc_data.write_bytes(resp, 4);
                    status_str = "USB TIMEOUT";
                    last_err = 99;
                }
                ui_dirty = 1;
            }
        }

        if (ui_dirty) {
            ui_dirty = 0;
            /* Draw live UI */
            memset(menu_fb, 0, sizeof(menu_fb));
            menu_draw_text(2, 1, "FX FLASH", 0x351Fu);
            draw_hex8(56, 1, id[0], 0xFFE0u);
            draw_hex8(70, 1, id[1], 0xFFE0u);
            draw_hex8(84, 1, id[2], 0xFFE0u);

            if (n_games > 0 && total_chunks == 0) {
                menu_draw_text(2, 10, "FX GAMES", 0x07E0u);
                draw_uint(56, 10, n_games, 0xFFFFu);
                for (uint32_t row = 0; row < 5 && (scroll + row) < n_games; row++) {
                    uint32_t idx = scroll + row;
                    int y = 20 + (int)row * 9;
                    draw_uint(2, y, idx + 1u, 0x8410u);
                    menu_draw_text(24, y, fx_games[idx].title, (row == 0) ? 0xFFFFu : 0xAD55u);
                }
            } else {
                menu_draw_text(2, 11, "FREE", 0x8410u);
                draw_uint(30, 11, fx_map.free_blocks, 0x07E0u);
                menu_draw_text(62, 11, "DEL", 0x8410u);
                draw_uint(86, 11, fx_map.reclaimable_blocks, 0xFFE0u);

                menu_draw_text(2, 21, "XTR", 0x8410u);
                draw_uint(24, 21, fx_map.xtron_blocks, 0xFFE0u);
                menu_draw_text(52, 21, "LP", 0x8410u);
                draw_uint(68, 21, fx_map.total_live_pages / 4u, 0x351Fu); /* KB of live Xtron data */
                menu_draw_text(106, 21, "K", 0x8410u);

                menu_draw_text(2, 33, status_str, last_err ? 0xF800u : 0x07E0u);
                menu_draw_text(74, 33, "RX", 0x8410u);
                draw_uint(90, 33, cdc_data.rx_total, 0xFFFFu);

                if (total_chunks > 0) {
                    draw_uint(2, 43, last_chunk, 0xFFFFu);
                    menu_draw_text(26, 43, "OF", 0x8410u);
                    draw_uint(42, 43, total_chunks, 0xFFFFu);
                    uint32_t bar_w = (last_chunk * 120u) / total_chunks;
                    if (bar_w > 120u) bar_w = 120u;
                    menu_fill_rect(4, 53, 120, 7, 0x2104u);
                    menu_fill_rect(4, 53, (int)bar_w, 7, 0x07E0u);
                } else {
                    menu_draw_text(2, 53, "RUN PYTHON SCRIPT", 0x8410u);
                }
            }

            lcd_blit_menu(pad_x, pad_y);
        }

        uint8_t cur = read_buttons_raw();
        uint8_t pressed = (uint8_t)(cur & ~prev);
        prev = cur;
        if (n_games > 0) {
            if ((pressed & AB_BTN_UP) && scroll > 0) { scroll--; ui_dirty = 1; }
            if ((pressed & AB_BTN_DOWN) && scroll + 1u < n_games) { scroll++; ui_dirty = 1; }
            if ((pressed & AB_BTN_LEFT) && scroll >= 10) { scroll -= 10; ui_dirty = 1; }
            if ((pressed & AB_BTN_RIGHT) && scroll + 10u < n_games) { scroll += 10; ui_dirty = 1; }
        }
    }
}

/* Full-screen 160x128 Settings Menu (reuses menu_fb as 160x16 strip buffer, zero extra SRAM!) */
static void settings_draw_str(uint16_t *strip, int strip_h, int x, int y, const char *s, uint16_t color) {
    while (*s && x < DISP_W - 5) {
        const uint8_t *g = glyph_for(*s++);
        for (int col = 0; col < 5; col++) {
            uint8_t bits = g[col];
            for (int row = 0; row < 7; row++) {
                if (bits & (1u << row)) {
                    int px = x + col, py = y + row;
                    if (px >= 0 && px < DISP_W && py >= 0 && py < strip_h) {
                        strip[px * strip_h + py] = color;
                    }
                }
            }
        }
        x += 6;
    }
}

static void settings_blit_strip(int y, int h, const uint16_t *strip) {
    lcd_set_window(0, y, DISP_W, h);
    gpio_write(PIN_DC, 0);
    gpio_write(PIN_CS, 0);
    spi1_tx_byte(0x2C);
    spi1_wait_done();
    gpio_write(PIN_DC, 1);
    int total = DISP_W * h;
    for (int i = 0; i < total; i++) {
        uint16_t c = strip[i] ^ DISP_XOR16;
        spi1_tx_byte((uint8_t)(c >> 8));
        spi1_tx_byte((uint8_t)(c & 0xFFu));
    }
    spi1_wait_done();
    gpio_write(PIN_CS, 1);
}

/* Returns 1 if user chose EXIT GAME (in_game == 1), 0 otherwise. */
static int run_settings_menu(int pad_x, int pad_y, int in_game) {
    uint32_t sel = 0;
    int dirty = 1;
    int cfg_changed = 0;
    const uint32_t count = in_game ? 7u : 8u;

    /* Wait for touch buttons to be released so a long-press entry doesn't immediately close */
    while (gpio_read(PIN_MENU) == 0 || gpio_read(PIN_MENU2) == 0) { HAL_Delay(15); }
    uint8_t prev = read_buttons_raw();

    lcd_fill_rect(0, 0, DISP_W, DISP_H, 0x0000u);

    uint16_t *strip = menu_fb; /* 16 KB holds up to 160x51 */
    const char *title = in_game ? "PAUSED" : "SETTINGS";
    int tlen = in_game ? 6 : 8;
    for (int i = 0; i < DISP_W * 16; i++) strip[i] = 0x0000u;
    settings_draw_str(strip, 16, (DISP_W - tlen * 6) / 2, 4, title, 0x351Fu);
    for (int x = 8; x < DISP_W - 8; x++) strip[x * 16 + 14] = 0x2104u;
    settings_blit_strip(0, 16, strip);

    int exit_game = 0;
    while (1) {
        if (gpio_read(PIN_MENU) == 0 || gpio_read(PIN_MENU2) == 0) {
            while (gpio_read(PIN_MENU) == 0 || gpio_read(PIN_MENU2) == 0) { HAL_Delay(15); }
            break;
        }

        if (dirty) {
            dirty = 0;
            const char *vol_val = (g_sound_vol == 0) ? "OFF"
                                : (g_sound_vol == 1) ? "LOW"
                                : (g_sound_vol == 2) ? "MED"
                                :                      "HIGH";
            static const char *BL_VALS[5] = { "10", "25", "50", "75", "100" };
            const char *names_game[7] = {
                "RESUME", "VOLUME", "BRIGHT", "SCALE", "SWAP AB", "HUD", "EXIT GAME"
            };
            const char *vals_game[7] = {
                "", vol_val, BL_VALS[g_bl_level], g_scale_full ? "FULL" : "1X",
                g_swap_ab ? "ON" : "OFF", g_hud_on ? "ON" : "OFF", ""
            };
            const char *names_menu[8] = {
                "VOLUME", "BRIGHT", "SCALE", "SWAP AB", "HUD", "USB UPLOAD", "SELF TEST", "BACK"
            };
            const char *vals_menu[8] = {
                vol_val, BL_VALS[g_bl_level], g_scale_full ? "FULL" : "1X",
                g_swap_ab ? "ON" : "OFF", g_hud_on ? "ON" : "OFF", ">", ">", ""
            };
            const char **names = in_game ? names_game : names_menu;
            const char **vals  = in_game ? vals_game  : vals_menu;
            int row_step = in_game ? 15 : 13;
            int row_y0   = in_game ? 20 : 19;

            for (uint32_t i = 0; i < count; i++) {
                int y = row_y0 + (int)i * row_step;
                uint16_t bg = (i == sel) ? 0x10A4u : 0x0000u;
                for (int x = 0; x < DISP_W; x++) {
                    uint16_t c = (x >= 4 && x < DISP_W - 4) ? bg : 0x0000u;
                    for (int r = 0; r < 12; r++) strip[x * 12 + r] = c;
                }
                if (i == sel) {
                    settings_draw_str(strip, 12, 8, 2, ">", 0x351Fu);
                }
                uint16_t name_col = (i == sel) ? 0xFFFFu : 0xAD55u;
                uint16_t val_col  = (i == sel) ? 0x07E0u : 0x7BEFu;
                settings_draw_str(strip, 12, 18, 2, names[i], name_col);
                if (vals[i][0] != '\0') {
                    int vlen = 0;
                    while (vals[i][vlen]) vlen++;
                    int vx = DISP_W - 10 - vlen * 6;
                    settings_draw_str(strip, 12, vx, 2, vals[i], val_col);
                }
                settings_blit_strip(y, 12, strip);
            }
        }

        HAL_Delay(25);
        uint8_t cur = read_buttons_raw();
        uint8_t pressed = (uint8_t)(cur & ~prev);
        prev = cur;

        /* Wrap/cycle UP and DOWN seamlessly */
        if (pressed & AB_BTN_UP)   { sel = (sel == 0) ? (count - 1u) : (sel - 1u); dirty = 1; }
        if (pressed & AB_BTN_DOWN) { sel = (sel + 1u >= count) ? 0u : (sel + 1u);  dirty = 1; }

        int step_dir = 0;
        if (pressed & AB_BTN_RIGHT) step_dir = 1;
        else if (pressed & AB_BTN_LEFT) step_dir = -1;
        else if (pressed & (AB_BTN_A | AB_BTN_B)) step_dir = 1;

        if (step_dir != 0) {
            /* Map row index to setting action cleanly for both in-game and launcher menus */
            int opt = in_game ? (int)sel - 1 : (int)sel;
            if (in_game && sel == 0 && (pressed & (AB_BTN_A | AB_BTN_B))) {
                break; /* RESUME */
            } else if (in_game && sel == 6 && (pressed & (AB_BTN_A | AB_BTN_B))) {
                exit_game = 1;
                break; /* EXIT GAME */
            } else if (opt == 0) {
                g_sound_vol = (g_sound_vol + (step_dir > 0 ? 1 : 3)) & 3;
                g_audio_last_hz = 0;
                if (g_sound_vol > 0) { audio_set_tone(880u); HAL_Delay(50); audio_stop(); }
                else { audio_stop(); }
                cfg_changed = 1; dirty = 1;
            } else if (opt == 1) {
                backlight_set_level((g_bl_level + (step_dir > 0 ? 1 : 4)) % 5);
                cfg_changed = 1; dirty = 1;
            } else if (opt == 2) {
                g_scale_full = !g_scale_full;
                cfg_changed = 1; dirty = 1;
            } else if (opt == 3) {
                g_swap_ab = !g_swap_ab;
                cfg_changed = 1; dirty = 1;
            } else if (opt == 4) {
                g_hud_on = !g_hud_on;
                cfg_changed = 1; dirty = 1;
            } else if (!in_game && (pressed & (AB_BTN_A | AB_BTN_B)) && opt == 5) {
                HAL_Delay(150);
                lcd_fill_rect(0, 0, DISP_W, DISP_H, 0x0000u);
                run_flash_inspector(pad_x, pad_y);
                fx_store_scan(&g_fx_map, ext_flash_read_raw);
                fx_rebuild_catalog();
                lcd_fill_rect(0, 0, DISP_W, DISP_H, 0x0000u);
                for (int i = 0; i < DISP_W * 16; i++) strip[i] = 0x0000u;
                settings_draw_str(strip, 16, (DISP_W - tlen * 6) / 2, 4, title, 0x351Fu);
                for (int x = 8; x < DISP_W - 8; x++) strip[x * 16 + 14] = 0x2104u;
                settings_blit_strip(0, 16, strip);
                dirty = 1;
            } else if (!in_game && (pressed & (AB_BTN_A | AB_BTN_B)) && opt == 6) {
                HAL_Delay(150);
                lcd_fill_rect(0, 0, DISP_W, DISP_H, 0x0000u);
                run_self_test(pad_x, pad_y);
                lcd_fill_rect(0, 0, DISP_W, DISP_H, 0x0000u);
                for (int i = 0; i < DISP_W * 16; i++) strip[i] = 0x0000u;
                settings_draw_str(strip, 16, (DISP_W - tlen * 6) / 2, 4, title, 0x351Fu);
                for (int x = 8; x < DISP_W - 8; x++) strip[x * 16 + 14] = 0x2104u;
                settings_blit_strip(0, 16, strip);
                dirty = 1;
            } else if (!in_game && (pressed & (AB_BTN_A | AB_BTN_B)) && opt == 7) {
                HAL_Delay(120);
                break;
            }
            prev = read_buttons_raw();
        }
    }

    if (cfg_changed) {
        FxSavedSettings s;
        s.sound_vol  = (uint8_t)g_sound_vol;
        s.bl_level   = (uint8_t)g_bl_level;
        s.scale_full = (uint8_t)g_scale_full;
        s.swap_ab    = (uint8_t)g_swap_ab;
        s.hud_on     = (uint8_t)g_hud_on;
        fx_save_write_settings(&g_fx_map, ext_flash_read_raw, ext_flash_prog_page,
                               ext_flash_erase_64k, &s, in_game ? NULL : g_pool.upload_buf);
    }

    lcd_fill_rect(0, 0, DISP_W, DISP_H, 0x0000u);
    return exit_game;
}

static void draw_hex16_buf(uint16_t *buf, int buf_h, int x, int y, uint16_t v, uint16_t color) {
    static const char HEX[] = "0123456789ABCDEF";
    char s[5] = { HEX[(v >> 12) & 0xF], HEX[(v >> 8) & 0xF], HEX[(v >> 4) & 0xF], HEX[v & 0xF], '\0' };
    for (int k = 0; k < 4; k++) {
        const uint8_t *g = glyph_for(s[k]);
        for (int col = 0; col < 5; col++) {
            uint8_t bits = g[col];
            for (int row = 0; row < 7; row++) {
                if (bits & (1u << row)) buf[(x + col) * buf_h + (y + row)] = color;
            }
        }
        x += 6;
    }
}

static void draw_str_buf(uint16_t *buf, int buf_h, int x, int y, const char *s, uint16_t color) {
    while (*s) {
        const uint8_t *g = glyph_for(*s++);
        for (int col = 0; col < 5; col++) {
            uint8_t bits = g[col];
            for (int row = 0; row < 7; row++) {
                if (bits & (1u << row)) buf[(x + col) * buf_h + (y + row)] = color;
            }
        }
        x += 6;
    }
}

static void draw_dec_buf(uint16_t *buf, int buf_h, int x, int y, uint32_t v, uint16_t color) {
    char tmp[12], out[12];
    int t = 0, i = 0;
    if (v == 0) out[i++] = '0';
    else {
        while (v > 0 && t < 10) { tmp[t++] = (char)('0' + (v % 10u)); v /= 10u; }
        while (t > 0) out[i++] = tmp[--t];
    }
    out[i] = '\0';
    draw_str_buf(buf, buf_h, x, y, out, color);
}

/* Blit a 152x18 bezel strip at (4, y) */
static void lcd_blit_bezel_strip(int x, int y, int w, int h, const uint16_t *buf) {
    lcd_set_window(x, y, w, h);
    gpio_write(PIN_DC, 0); gpio_write(PIN_CS, 0); spi1_tx_byte(0x2C); spi1_wait_done();
    gpio_write(PIN_DC, 1);
    int total = w * h;
    for (int i = 0; i < total; i++) {
        uint16_t c = buf[i] ^ DISP_XOR16;
        spi1_tx_byte((uint8_t)(c >> 8)); spi1_tx_byte((uint8_t)(c & 0xFFu));
    }
    spi1_wait_done(); gpio_write(PIN_CS, 1);
}

/* Blit a 1024-byte 128x64 SSD1306 title-card bitmap (from built-in cats, ABFXGAME, or ABFXCART) */
static void lcd_blit_card_1bit(const uint8_t card[1024], int pad_x, int pad_y) {
    if (g_scale_full) {
        lcd_blit_1bit_160x80(card, 0u, 0u);
        return;
    }
    for (int x = 0; x < 128; x++) {
        uint16_t *col_dst = &menu_fb[x * 64];
        for (int page = 0; page < 8; page++) {
            uint8_t b = card[page * 128 + x];
            for (int bit = 0; bit < 8; bit++) {
                *col_dst++ = (b & (1u << bit)) ? 0xFFFFu : 0x0000u;
            }
        }
    }
    lcd_blit_menu(pad_x, pad_y);
}

static void lcd_blit_fx_card(uint16_t header_page, int is_cat, int pad_x, int pad_y) {
    uint8_t card[1024];
    if (g_standalone_mode) {
        if (is_cat && header_page < FX_BUILTIN_CAT_COUNT) {
            lcd_blit_card_1bit(FX_BUILTIN_CATS[header_page].bitmap, pad_x, pad_y);
            return;
        } else if (!is_cat && header_page < g_fx_map.game_count) {
            if (fx_game_read(&g_fx_map.games[header_page], ext_flash_read_raw, 0u, card, 1024u) != 1024u) {
                memset(card, 0, sizeof(card));
            }
            lcd_blit_card_1bit(card, pad_x, pad_y);
            return;
        }
    }
    uint32_t addr = ((uint32_t)header_page + 1u) * 256u;
    if (fx_store_read(&g_fx_map, ext_flash_read_raw, addr, card, 1024u) != 1024u) {
        memset(card, 0, sizeof(card));
    }
    lcd_blit_card_1bit(card, pad_x, pad_y);
}

static void lcd_draw_fx_launcher_bezels(uint32_t cat_idx, int32_t item_idx) {
    static uint16_t strip[152 * 18];

    /* Top bezel (152x10): Category name on left, index/total on right */
    for (int i = 0; i < 152 * 10; i++) strip[i] = 0x0000u;
    if (cat_idx < g_fx_cat_count) {
        const FXCategoryEntry *cat = &g_fx_cats[cat_idx];
        char cat_name[17];
        int k = 0;
        while (cat->title[k] && k < 16) { cat_name[k] = cat->title[k]; k++; }
        cat_name[k] = '\0';
        draw_str_buf(strip, 10, 2, 1, cat_name, 0x351Fu);

        if (item_idx < 0) {
            draw_dec_buf(strip, 10, 114, 1, cat_idx + 1u, 0xFFE0u);
            draw_str_buf(strip, 10, 128, 1, "-", 0x8410u);
            draw_dec_buf(strip, 10, 134, 1, g_fx_cat_count, 0x8410u);
        } else {
            draw_dec_buf(strip, 10, 106, 1, (uint32_t)item_idx + 1u, 0xFFFFu);
            draw_str_buf(strip, 10, 124, 1, "-", 0x8410u);
            draw_dec_buf(strip, 10, 130, 1, cat->game_count, 0x07E0u);
        }
    }
    lcd_blit_bezel_strip(4, 10, 152, 10, strip);

    /* Bottom bezel (152x18): Line 1 = Game Title or Category prompt, Line 2 = Controls */
    for (int i = 0; i < 152 * 18; i++) strip[i] = 0x0000u;
    if (cat_idx < g_fx_cat_count) {
        const FXCategoryEntry *cat = &g_fx_cats[cat_idx];
        if (item_idx < 0) {
            draw_str_buf(strip, 18, 2, 1, "CATEGORY", 0xFFE0u);
            draw_dec_buf(strip, 18, 56, 1, cat->game_count, 0x07E0u);
            draw_str_buf(strip, 18, 78, 1, "GAMES", 0xFFFFu);
            draw_str_buf(strip, 18, 2, 10, "A-ENTER  UD-CAT  MENU", 0x8410u);
        } else {
            uint32_t gidx = (uint32_t)cat->first_game_idx + (uint32_t)item_idx;
            if (gidx < g_fx_game_count) {
                draw_str_buf(strip, 18, 2, 1, g_fx_games[gidx].title, 0xFFFFu);
            }
            draw_str_buf(strip, 18, 2, 10, "LR-GAME  UD-CAT  A-GO", 0x8410u);
        }
    }
    lcd_blit_bezel_strip(4, DISP_H - 22, 152, 18, strip);
}

/* Authentic Arduboy FX Graphical 128x64 Title-Card Launcher */
static uint32_t run_launcher_menu(int pad_x, int pad_y, uint32_t initial_sel) {
    uint32_t cur_cat = 0;
    int32_t  cur_item = -1; /* -1 = Category cover card (default on first boot), 0..N-1 = Game card */

    /* Locate initial_sel inside its category if returning from a game */
    if (g_fx_cat_count > 0 && initial_sel < g_fx_game_count) {
        for (uint32_t c = 0; c < g_fx_cat_count; c++) {
            uint32_t first = g_fx_cats[c].first_game_idx;
            uint32_t cnt   = g_fx_cats[c].game_count;
            if (initial_sel >= first && initial_sel < first + cnt) {
                cur_cat = c;
                cur_item = (int32_t)(initial_sel - first);
                break;
            }
        }
    }

    uint8_t prev = read_buttons_raw();
    uint32_t repeat_t0 = 0;
    uint8_t  repeat_btn = 0;
    int ui_dirty = 1;
    uint32_t blink = 0;

    while (1) {
        if (g_fx_game_count == 0 || g_fx_cat_count == 0) {
            run_settings_menu(pad_x, pad_y, 0);
            if (g_fx_game_count == 0 || g_fx_cat_count == 0) continue;
            cur_cat = 0;
            cur_item = 0;
            ui_dirty = 1;
            prev = read_buttons_raw();
        }

        if (gpio_read(PIN_MENU) == 0) {
            HAL_Delay(150);
            run_settings_menu(pad_x, pad_y, 0);
            lcd_fill_rect(0, 0, DISP_W, DISP_H, 0x0000u);
            if (cur_cat >= g_fx_cat_count) { cur_cat = 0; cur_item = 0; }
            ui_dirty = 1;
            prev = read_buttons_raw();
            continue;
        }

        /* Left touch button '<': short tap -> category cover; long press (~700ms) -> delete standalone game */
        if (gpio_read(PIN_MENU2) == 0 && cur_item >= 0) {
            uint32_t t0 = HAL_GetTick();
            int long_held = 0;
            while (gpio_read(PIN_MENU2) == 0) {
                if (g_standalone_mode && (HAL_GetTick() - t0 >= 700u)) { long_held = 1; break; }
                HAL_Delay(15);
            }
            if (long_held) {
                const FXCategoryEntry *cat = &g_fx_cats[cur_cat];
                uint32_t gidx = (uint32_t)cat->first_game_idx + (uint32_t)cur_item;
                if (gidx < g_fx_game_count) {
                    const FxStandaloneGame *sg = &g_fx_map.games[g_fx_games[gidx].header_page];
                    lcd_fill_rect(0, 0, DISP_W, DISP_H, 0x0000u);
                    memset(menu_fb, 0, sizeof(menu_fb));
                    menu_draw_text(10, 6,  "DELETE GAME?", 0xF800u);
                    menu_draw_text(4,  24, sg->title, 0xFFFFu);
                    menu_draw_text(10, 46, "A-YES   B-NO", 0x07E0u);
                    lcd_blit_menu(pad_x, pad_y);
                    while (gpio_read(PIN_MENU2) == 0) { HAL_Delay(15); }
                    uint8_t p2 = read_buttons_raw();
                    while (1) {
                        HAL_Delay(20);
                        uint8_t c2 = read_buttons_raw();
                        uint8_t pr = (uint8_t)(c2 & ~p2);
                        p2 = c2;
                        if (pr & AB_BTN_A) {
                            fx_store_delete_game(&g_fx_map, sg->game_id, ext_flash_read_raw,
                                                 ext_flash_prog_page, ext_flash_erase_64k);
                            fx_rebuild_catalog();
                            if (cur_cat >= g_fx_cat_count) cur_cat = 0;
                            cur_item = -1;
                            break;
                        }
                        if ((pr & AB_BTN_B) || gpio_read(PIN_MENU) == 0) break;
                    }
                    lcd_fill_rect(0, 0, DISP_W, DISP_H, 0x0000u);
                }
            } else {
                cur_item = -1;
            }
            ui_dirty = 1;
            prev = read_buttons_raw();
            continue;
        }

        /* Keep LEDs off in launcher, except gentle low-battery red blink */
        (void)blink;
        batt_update_led(HAL_GetTick());

        if (ui_dirty) {
            ui_dirty = 0;
            const FXCategoryEntry *cat = &g_fx_cats[cur_cat];
            if (cat->game_count == 0) cur_item = -1;
            else if (cur_item >= (int32_t)cat->game_count) cur_item = (int32_t)cat->game_count - 1;

            uint16_t hdr_page = (cur_item < 0)
                ? cat->header_page
                : g_fx_games[cat->first_game_idx + (uint32_t)cur_item].header_page;

            lcd_blit_fx_card(hdr_page, cur_item < 0, pad_x, pad_y);
            lcd_draw_fx_launcher_bezels(cur_cat, cur_item);
        }

        HAL_Delay(16);
        uint8_t cur = read_buttons_raw();
        uint8_t pressed = (uint8_t)(cur & ~prev);
        uint32_t now = HAL_GetTick();

        /* Smooth auto-repeat when holding LEFT/RIGHT/UP/DOWN */
        uint8_t dir = cur & (AB_BTN_LEFT | AB_BTN_RIGHT | AB_BTN_UP | AB_BTN_DOWN);
        if (dir && dir == repeat_btn) {
            if (now - repeat_t0 >= 280u) {
                pressed |= dir;
                repeat_t0 = now - 180u; /* ~100ms repeat rate */
            }
        } else {
            repeat_btn = dir;
            repeat_t0 = now;
        }
        prev = cur;

        const FXCategoryEntry *cat = &g_fx_cats[cur_cat];
        if (pressed & AB_BTN_UP) {
            cur_cat = (cur_cat > 0) ? (cur_cat - 1u) : (g_fx_cat_count - 1u);
            cur_item = -1; /* Show category cover art card, just like Arduboy FX */
            ui_dirty = 1;
        } else if (pressed & AB_BTN_DOWN) {
            cur_cat = (cur_cat + 1u < g_fx_cat_count) ? (cur_cat + 1u) : 0u;
            cur_item = -1;
            ui_dirty = 1;
        } else if (pressed & AB_BTN_LEFT) {
            if (cat->game_count > 0) {
                if (cur_item <= 0) cur_item = (int32_t)cat->game_count - 1;
                else cur_item--;
                ui_dirty = 1;
            }
        } else if (pressed & AB_BTN_RIGHT) {
            if (cat->game_count > 0) {
                if (cur_item < 0 || cur_item + 1 >= (int32_t)cat->game_count) cur_item = 0;
                else cur_item++;
                ui_dirty = 1;
            }
        } else if (pressed & (AB_BTN_A | AB_BTN_B)) {
            if (cur_item < 0) {
                /* Enter this category's first game */
                if (cat->game_count > 0) {
                    cur_item = 0;
                    ui_dirty = 1;
                }
            } else {
                uint32_t gidx = (uint32_t)cat->first_game_idx + (uint32_t)cur_item;
                if (gidx < g_fx_game_count) {
                    gpio_write(PIN_LEDB, 0);
                    HAL_Delay(120);
                    return gidx;
                }
            }
        }
    }
}

static void lcd_draw_bezel_stats(uint32_t fps, uint32_t cpu_ms, uint32_t blt_ms, uint32_t t0_hz, uint16_t pc, uint8_t oled_mode, uint8_t start_line) {
    /* Top bezel: FPS */
    static uint16_t top_hud[40 * 8];
    for (int i = 0; i < 40 * 8; i++) top_hud[i] = 0x0000u;
    draw_dec_buf(top_hud, 8, 2, 0, fps, 0x07E0u);
    draw_str_buf(top_hud, 8, 16, 0, "FPS", 0x07E0u);
    lcd_set_window(DISP_W - 44, 4, 40, 8);
    gpio_write(PIN_DC, 0); gpio_write(PIN_CS, 0); spi1_tx_byte(0x2C); spi1_wait_done();
    gpio_write(PIN_DC, 1);
    for (int i = 0; i < 40 * 8; i++) {
        uint16_t c = top_hud[i] ^ DISP_XOR16;
        spi1_tx_byte((uint8_t)(c >> 8)); spi1_tx_byte((uint8_t)(c & 0xFFu));
    }
    spi1_wait_done(); gpio_write(PIN_CS, 1);

    /* Bottom bezel (152x18): Line1 = C<cpu_ms> B<blt_ms> T<t0/s>, Line2 = PC <hex> F<flushes> B<KB> */
    static uint16_t bot_hud[152 * 18];
    for (int i = 0; i < 152 * 18; i++) bot_hud[i] = 0x0000u;
    draw_str_buf(bot_hud, 18, 2,   1, "C", 0x8410u);
    draw_dec_buf(bot_hud, 18, 9,   1, cpu_ms, 0xFFE0u);
    draw_str_buf(bot_hud, 18, 34,  1, "B", 0x8410u);
    draw_dec_buf(bot_hud, 18, 41,  1, blt_ms, 0x351Fu);
    draw_str_buf(bot_hud, 18, 66,  1, "T", 0x8410u);
    draw_dec_buf(bot_hud, 18, 73,  1, t0_hz, 0x07E0u);
    draw_str_buf(bot_hud, 18, 2,  10, "PC", 0x8410u);
    draw_hex16_buf(bot_hud, 18, 18, 10, pc, 0xFFFFu);
    draw_str_buf(bot_hud, 18, 52, 10, "F", 0x8410u);
    draw_dec_buf(bot_hud, 18, 59, 10, oled_mode, 0x07E0u);
    draw_str_buf(bot_hud, 18, 84, 10, "B", 0x8410u);
    draw_dec_buf(bot_hud, 18, 91, 10, start_line, 0x07E0u);

    lcd_set_window(4, DISP_H - 22, 152, 18);
    gpio_write(PIN_DC, 0); gpio_write(PIN_CS, 0); spi1_tx_byte(0x2C); spi1_wait_done();
    gpio_write(PIN_DC, 1);
    for (int i = 0; i < 152 * 18; i++) {
        uint16_t c = bot_hud[i] ^ DISP_XOR16;
        spi1_tx_byte((uint8_t)(c >> 8)); spi1_tx_byte((uint8_t)(c & 0xFFu));
    }
    spi1_wait_done(); gpio_write(PIN_CS, 1);
}

int main() {
    gpio_enable_all_clocks();

    /* Load hardware pinout & display parameters from Xtron Pro CF2 table */
    const CF2ConfigTable *cf2 = cf2_find_table();
    PIN_SCK      = (uint32_t)cf2_get(cf2, CFG_PIN_DISPLAY_SCK,  PA_5)  & CFG_PIN_NAME_MSK;
    PIN_MISO     = (uint32_t)cf2_get(cf2, 10,                   PA_6)  & CFG_PIN_NAME_MSK; /* CFG_PIN_MISO */
    PIN_MOSI     = (uint32_t)cf2_get(cf2, CFG_PIN_DISPLAY_MOSI, PA_7)  & CFG_PIN_NAME_MSK;
    PIN_CS       = (uint32_t)cf2_get(cf2, CFG_PIN_DISPLAY_CS,   PB_12) & CFG_PIN_NAME_MSK;
    PIN_FLASH_CS = (uint32_t)cf2_get(cf2, 9,                    PB_2)  & CFG_PIN_NAME_MSK; /* CFG_PIN_FLASH_CS */
    PIN_DC    = (uint32_t)cf2_get(cf2, CFG_PIN_DISPLAY_DC,   PB_4)  & CFG_PIN_NAME_MSK;
    PIN_RST   = (uint32_t)cf2_get(cf2, CFG_PIN_DISPLAY_RST,  PC_12) & CFG_PIN_NAME_MSK;
    int32_t raw_bl = cf2_get(cf2, CFG_PIN_DISPLAY_BL, PB_9);
    PIN_BL    = (uint32_t)raw_bl & CFG_PIN_NAME_MSK;
    BL_ON     = ((uint32_t)raw_bl & CFG_PIN_CONFIG_ACTIVE_LO) ? 0 : 1;

    DISP_W    = cf2_get(cf2, CFG_DISPLAY_WIDTH,  160);
    DISP_H    = cf2_get(cf2, CFG_DISPLAY_HEIGHT, 128);
    uint32_t cfg0 = (uint32_t)cf2_get(cf2, CFG_DISPLAY_CFG0, 0x40);
    DISP_MADCTL = (uint8_t)(cfg0 & 0xFFu);
    DISP_OFFX   = (int)((cfg0 >> 8) & 0xFFu);
    DISP_OFFY   = (int)((cfg0 >> 16) & 0xFFu);
    DISP_XOR16  = (cfg0 & 0x01000000u) ? 0xFFFFu : 0x0000u;
    DISP_FRMCTR = (uint32_t)cf2_get(cf2, CFG_DISPLAY_CFG1, 0x000603) & 0xFFFFFFu;

    PIN_UP    = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_UP,    PC_9)  & CFG_PIN_NAME_MSK;
    PIN_DOWN  = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_DOWN,  PC_11) & CFG_PIN_NAME_MSK;
    PIN_LEFT  = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_LEFT,  PC_10) & CFG_PIN_NAME_MSK;
    PIN_RIGHT = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_RIGHT, PC_8)  & CFG_PIN_NAME_MSK;
    PIN_A     = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_A,     PC_0)  & CFG_PIN_NAME_MSK;
    PIN_B     = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_B,     PC_1)  & CFG_PIN_NAME_MSK;
    PIN_MENU  = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_MENU,  PA_4)  & CFG_PIN_NAME_MSK;
    PIN_MENU2 = (uint32_t)cf2_get(cf2, 74,                PB_13) & CFG_PIN_NAME_MSK; /* CFG_PIN_BTN_MENU2 */

    gpio_init_out(PIN_LEDR, 0);
    gpio_init_out(PIN_LEDB, 0);

    gpio_init_in_pullup(PIN_UP);
    gpio_init_in_pullup(PIN_DOWN);
    gpio_init_in_pullup(PIN_LEFT);
    gpio_init_in_pullup(PIN_RIGHT);
    gpio_init_in_pullup(PIN_A);
    gpio_init_in_pullup(PIN_B);
    gpio_init_in_pullup(PIN_MENU);
    gpio_init_in_pullup(PIN_MENU2);

    gpio_init_out(PIN_FLASH_CS, 1); /* Deselect external SPI flash before touching SPI1/LCD */
    batt_init();
    audio_init();
    lcd_init();

    int pad_x = (DISP_W > 128) ? ((DISP_W - 128) / 2) : 0;
    int pad_y = (DISP_H > 64)  ? ((DISP_H - 64) / 2)  : 0;

    /* Scan 16MB external SPI flash for uploaded Arduboy FX 381-game cart & saved settings */
    fx_store_scan(&g_fx_map, ext_flash_read_raw);
    {
        FxSavedSettings saved;
        if (fx_save_load_settings(&g_fx_map, ext_flash_read_raw, &saved)) {
            if (saved.sound_vol <= 3u)  g_sound_vol  = saved.sound_vol;
            if (saved.bl_level <= 4u)   backlight_set_level(saved.bl_level);
            if (saved.scale_full <= 1u) g_scale_full = saved.scale_full;
            if (saved.swap_ab <= 1u)    g_swap_ab    = saved.swap_ab;
            if (saved.hud_on <= 1u)     g_hud_on     = saved.hud_on;
        }
    }
    fx_rebuild_catalog();

    uint32_t last_sel = 0xFFFFFFFFu; /* Start on first Category cover card at boot */

    while (1) {
        audio_stop();
        lcd_fill_rect(0, 0, DISP_W, DISP_H, 0x0000u);
        uint32_t game_idx = run_launcher_menu(pad_x, pad_y, last_sel);
        last_sel = game_idx;

        /* Load selected game's AVR flash (up to 32 KB) from 16MB external SPI flash into RAM */
        const FXGameEntry *ge = &g_fx_games[game_idx];
        const FxStandaloneGame *sg = (g_standalone_mode && ge->header_page < g_fx_map.game_count)
            ? &g_fx_map.games[ge->header_page] : NULL;
        uint32_t prog_sz = ge->prog_bytes;
        if (prog_sz > sizeof(g_game_flash)) prog_sz = sizeof(g_game_flash);
        memset(g_game_flash, 0xFF, sizeof(g_game_flash));
        if (sg) {
            fx_game_read(sg, ext_flash_read_raw, 1024u, g_game_flash, prog_sz);
        } else {
            fx_store_read(&g_fx_map, ext_flash_read_raw, (uint32_t)ge->prog_page * 256u, g_game_flash, prog_sz);
        }

        ArduboyGame dyn_game;
        dyn_game.name = ge->title;
        dyn_game.flash = g_game_flash;
        dyn_game.flash_size = prog_sz;
        dyn_game.fx_data = NULL;
        dyn_game.fx_size = 0;
        dyn_game.fx_base_addr = 0;
        dyn_game.run = avr_jit_run_wrapper;
        const ArduboyGame *game = &dyn_game;

        avr_jit_init(&g_pool.jit);
        arduboy_init(&cpu, game);
        fx_save_load_eeprom(&g_fx_map, ext_flash_read_raw, ge->prog_page, cpu.eeprom);
        memcpy(g_orig_eeprom, cpu.eeprom, sizeof(g_orig_eeprom));
        if (sg) {
            cpu.fx_read_cb = fx_standalone_read_cb;
            cpu.fx_read_ctx = (void *)sg;
        } else {
            cpu.fx_read_cb = fx_live_read_cb;
            cpu.fx_read_ctx = &g_fx_map;
        }
        memset(prev_fb, 0xFF, sizeof(prev_fb));
        /* Always clear launcher bezels to pure black before starting the game */
        lcd_fill_rect(0, 0, DISP_W, DISP_H, 0x0000u);

        uint32_t next_frame_ms = HAL_GetTick();
        uint32_t frame_phase = 0;
        uint32_t fps_t0 = next_frame_ms;
        uint32_t fps_cnt = 0;
        uint32_t cpu_ms_acc = 0;
        uint32_t blt_ms_acc = 0;
        uint32_t t0_prev = 0;
        uint32_t menu_hold_t0 = 0;
        uint32_t last_ee_writes = 0;
        uint32_t ee_dirty_t0 = 0;

        while (1) {
            /* Long-press (~600ms) either touch button ('<' or 'III') to open Pause/Settings menu */
            if (gpio_read(PIN_MENU) == 0 || gpio_read(PIN_MENU2) == 0) {
                uint32_t t = HAL_GetTick();
                if (menu_hold_t0 == 0) menu_hold_t0 = t;
                else if (t - menu_hold_t0 >= 600u) {
                    menu_hold_t0 = 0;
                    lcd_dma_wait();
                    audio_stop();
                    /* Flush any pending EEPROM writes on Pause so even power-off keeps saves */
                    if (ee_dirty_t0 != 0 && memcmp(g_orig_eeprom, cpu.eeprom, sizeof(g_orig_eeprom)) != 0) {
                        if (fx_save_write_eeprom(&g_fx_map, ext_flash_read_raw, ext_flash_prog_page,
                                                 ext_flash_erase_64k, ge->prog_page, cpu.eeprom, NULL) == 0) {
                            memcpy(g_orig_eeprom, cpu.eeprom, sizeof(g_orig_eeprom));
                            ee_dirty_t0 = 0;
                        }
                    }
                    if (run_settings_menu(pad_x, pad_y, 1)) {
                        /* Persist 1 KB EEPROM save to SPI flash only if modified (compacts if full) */
                        if (memcmp(g_orig_eeprom, cpu.eeprom, sizeof(g_orig_eeprom)) != 0) {
                            fx_save_write_eeprom(&g_fx_map, ext_flash_read_raw, ext_flash_prog_page,
                                                 ext_flash_erase_64k, ge->prog_page, cpu.eeprom,
                                                 g_pool.upload_buf);
                        }
                        break;
                    }
                    /* Resuming game: force clean redraw & reset frame pacer */
                    memset(prev_fb, 0xFF, sizeof(prev_fb));
                    next_frame_ms = HAL_GetTick();
                    fps_t0 = next_frame_ms;
                    fps_cnt = 0; cpu_ms_acc = 0; blt_ms_acc = 0;
                }
            } else {
                menu_hold_t0 = 0;
            }

            /* Optional A/B swap (default ON: Xtron right A -> Arduboy right B, left B -> left A) */
            uint8_t btns = read_buttons();
            if (g_swap_ab) {
                btns = (uint8_t)((btns & ~(AB_BTN_A | AB_BTN_B)) |
                       ((btns & AB_BTN_A) ? AB_BTN_B : 0u) |
                       ((btns & AB_BTN_B) ? AB_BTN_A : 0u));
            }
            arduboy_set_buttons(&cpu, btns);
            cpu.fb_dirty = 0;

            uint32_t tc0 = HAL_GetTick();
            arduboy_run_frame(&cpu, game);
            uint32_t tc1 = HAL_GetTick();
            cpu_ms_acc += (tc1 - tc0);

            audio_set_tone(cpu.tone_active ? cpu.tone_hz : 0u);

            if (cpu.fb_dirty && memcmp(prev_fb, cpu.fb_display, sizeof(prev_fb)) != 0) {
                memcpy(prev_fb, cpu.fb_display, sizeof(prev_fb));
                lcd_blit_ssd1306(&cpu, pad_x, pad_y);
                blt_ms_acc += (HAL_GetTick() - tc1);
            }

            uint32_t now = HAL_GetTick();
            /* Front LEDs off during gameplay, except gentle low-battery red blink (< 3.22 V) */
            batt_update_led(now);

            /* Auto-save EEPROM 2s after the game finishes writing (safe even if powered off!) */
            if (cpu.eeprom_write_count != last_ee_writes) {
                last_ee_writes = cpu.eeprom_write_count;
                ee_dirty_t0 = now ? now : 1u;
            } else if (ee_dirty_t0 != 0 && (now - ee_dirty_t0 >= 2000u)) {
                ee_dirty_t0 = 0;
                if (memcmp(g_orig_eeprom, cpu.eeprom, sizeof(g_orig_eeprom)) != 0) {
                    lcd_dma_wait();
                    if (fx_save_write_eeprom(&g_fx_map, ext_flash_read_raw, ext_flash_prog_page,
                                             ext_flash_erase_64k, ge->prog_page, cpu.eeprom, NULL) == 0) {
                        memcpy(g_orig_eeprom, cpu.eeprom, sizeof(g_orig_eeprom));
                    }
                }
            }

            fps_cnt++;
            if (now - fps_t0 >= 1000u) {
                uint32_t avg_c = fps_cnt ? (cpu_ms_acc / fps_cnt) : 0u;
                uint32_t avg_b = fps_cnt ? (blt_ms_acc / fps_cnt) : 0u;
                uint32_t t0_hz = cpu.t0_ovf_count - t0_prev;
                t0_prev = cpu.t0_ovf_count;
                if (g_hud_on) {
                    lcd_draw_bezel_stats(fps_cnt, avg_c, avg_b, t0_hz, cpu.pc, (uint8_t)(g_pool.jit.flushes > 255u ? 255u : g_pool.jit.flushes), (uint8_t)(g_pool.jit.pos >> 9));
                }
                fps_cnt = 0;
                cpu_ms_acc = 0;
                blt_ms_acc = 0;
                fps_t0 = now;
            }

            /* Pace to exact 60.000 Hz (16, 17, 17 ms = 50 ms per 3 frames -> T = 976.56/s) */
            next_frame_ms += (frame_phase == 0u) ? 16u : 17u;
            if (++frame_phase >= 3u) frame_phase = 0u;
            now = HAL_GetTick();
            if ((int32_t)(next_frame_ms - now) > 0) {
                HAL_Delay(next_frame_ms - now);
            } else if ((int32_t)(now - next_frame_ms) > 100) {
                next_frame_ms = now;
            }
        }
    }
}
