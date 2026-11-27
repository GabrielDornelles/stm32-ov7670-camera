/* OV7670 (no FIFO) on Nucleo-F446RE, register level.
 *
 * XCLK  PA8 (MCO1, 16 MHz)   SIOC PB10   SIOD PC12
 * VSYNC PB7   HREF PA4   PCLK PA6
 * D0 PA9  D1 PC7  D2 PC8  D3 PC9  D4 PC11  D5 PB6  D6 PB8  D7 PB9
 * Serial: USART2 PA2/PA3 -> ST-Link virtual COM port
 *
 * Protocol: the host sends a command, the board answers with one packet:
 *   A5 5A 'C' 'M' | type | status | u32 length (LE) | payload | u32 byte sum (LE)
 * Commands:
 *   'i'          camera ID and I2C line state
 *   'I'          reset and reconfigure the camera
 *   'f'          capture and send one frame
 *   'p'          sample the camera pins for 500 ms
 *   'z'          read every camera pin with a pull-up, then with a pull-down
 *   't'          send one frame of synthetic data, to test the serial link
 *   'v'          is the wire on PA0 powered? (digital input with pull-down)
 *   'd' pol      count DCMI events and bytes per line for 1 s
 *                pol bits: 0 PCLK rising, 1 VSYNC high, 2 HREF high
 *   'P' pol      set the capture polarity (same bits as 'd')
 *   'x' speed    slew rate of the XCLK pin, 0 (slow) to 3 (very high)
 *   'r' reg      read a camera register
 *   'w' reg val  write a camera register
 */
#include <string.h>
#include "stm32f4xx.h"
#include "camera_regs.h"

#define FRAME_W 160
#define FRAME_H 120
#define FRAME_BYTES (FRAME_W * FRAME_H * 2)
#define CAPTURE_BYTES (96 * 1024) /* larger than a frame, so we can measure its real size */
#define CAM_ADDR 0x21

static uint32_t frame[CAPTURE_BYTES / 4];
static volatile uint32_t ms;

/* DCMI polarity: PCLK falling edge, VSYNC high = blanking, HREF low = blanking.
 * On the rising edge this wiring produces false VSYNC pulses. */
static uint8_t capture_pol = 2;

static uint32_t dcmi_polarity(uint8_t pol)
{
    return ((pol & 1) ? DCMI_CR_PCKPOL : 0) | ((pol & 2) ? DCMI_CR_VSPOL : 0) |
           ((pol & 4) ? DCMI_CR_HSPOL : 0);
}

void SysTick_Handler(void) { ms++; }

static void delay_ms(uint32_t n)
{
    uint32_t start = ms;
    while (ms - start <= n) { }
}

static void delay_us(uint32_t n)
{
    uint32_t start = DWT->CYCCNT, cycles = n * 168;
    while (DWT->CYCCNT - start < cycles) { }
}

/* 168 MHz from the internal 16 MHz oscillator; APB1 42 MHz, APB2 84 MHz */
static void clock_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    PWR->CR |= PWR_CR_VOS;
    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    RCC->PLLCFGR = (8u << RCC_PLLCFGR_PLLM_Pos) | (168u << RCC_PLLCFGR_PLLN_Pos) |
                   (0u << RCC_PLLCFGR_PLLP_Pos) | (7u << RCC_PLLCFGR_PLLQ_Pos) |
                   (2u << RCC_PLLCFGR_PLLR_Pos) | RCC_PLLCFGR_PLLSRC_HSI;
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) { }
    RCC->CFGR = RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2; /* MCO1 = HSI, divide by 1 */
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) { }

    SysTick_Config(168000);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* mode: 0 input, 1 output, 2 alternate */
static void pin_cfg(GPIO_TypeDef *g, int pin, int mode, int af, int open_drain, int pull_up)
{
    g->AFR[pin / 8] = (g->AFR[pin / 8] & ~(0xFu << (4 * (pin % 8)))) |
                      ((uint32_t)af << (4 * (pin % 8)));
    g->OTYPER = (g->OTYPER & ~(1u << pin)) | ((uint32_t)open_drain << pin);
    g->OSPEEDR |= 3u << (2 * pin); /* very high speed */
    g->PUPDR = (g->PUPDR & ~(3u << (2 * pin))) | ((uint32_t)pull_up << (2 * pin));
    g->MODER = (g->MODER & ~(3u << (2 * pin))) | ((uint32_t)mode << (2 * pin));
}

static void gpio_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN |
                    RCC_AHB1ENR_DMA2EN;
    RCC->AHB2ENR |= RCC_AHB2ENR_DCMIEN;
    (void)RCC->AHB2ENR;

    pin_cfg(GPIOA, 5, 1, 0, 0, 0);  /* LED */
    pin_cfg(GPIOA, 0, 0, 0, 0, 2);  /* power test wire, pull-down */
    pin_cfg(GPIOA, 2, 2, 7, 0, 0);  /* USART2 TX */
    pin_cfg(GPIOA, 3, 2, 7, 0, 1);  /* USART2 RX */
    pin_cfg(GPIOA, 8, 2, 0, 0, 0);  /* MCO1 -> XCLK */

    pin_cfg(GPIOA, 4, 2, 13, 0, 0);  /* HSYNC */
    pin_cfg(GPIOA, 6, 2, 13, 0, 0);  /* PIXCLK */
    pin_cfg(GPIOB, 7, 2, 13, 0, 0);  /* VSYNC */
    pin_cfg(GPIOA, 9, 2, 13, 0, 0);  /* D0 */
    pin_cfg(GPIOC, 7, 2, 13, 0, 0);  /* D1 */
    pin_cfg(GPIOC, 8, 2, 13, 0, 0);  /* D2 */
    pin_cfg(GPIOC, 9, 2, 13, 0, 0);  /* D3 */
    pin_cfg(GPIOC, 11, 2, 13, 0, 0); /* D4 */
    pin_cfg(GPIOB, 6, 2, 13, 0, 0);  /* D5 */
    pin_cfg(GPIOB, 8, 2, 13, 0, 0);  /* D6 */
    pin_cfg(GPIOB, 9, 2, 13, 0, 0);  /* D7 */

    /* SCCB, bit-banged: open drain with internal pull-ups */
    GPIOB->BSRR = 1u << 10;
    GPIOC->BSRR = 1u << 12;
    pin_cfg(GPIOB, 10, 1, 0, 1, 1);
    pin_cfg(GPIOC, 12, 1, 0, 1, 1);
}

/* ---------- serial ---------- */

static void uart_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;
    USART2->BRR = (42000000u + BAUD / 2) / BAUD;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void uart_put(uint8_t c)
{
    while (!(USART2->SR & USART_SR_TXE)) { }
    USART2->DR = c;
}

/* returns -1 on timeout; timeout 0 waits forever */
static int uart_get(uint32_t timeout_ms)
{
    uint32_t start = ms;
    for (;;) {
        uint32_t sr = USART2->SR;
        if (sr & (USART_SR_RXNE | USART_SR_ORE))
            return (int)(USART2->DR & 0xFF);
        if (timeout_ms && ms - start > timeout_ms)
            return -1;
    }
}

/* the payload is head followed by data, so large frames need no copy */
static void send_packet2(uint8_t type, uint8_t status, const void *head, uint32_t head_len,
                         const void *data, uint32_t data_len)
{
    const uint8_t *h = head, *d = data;
    uint32_t len = head_len + data_len, sum = 0;
    uart_put(0xA5); uart_put(0x5A); uart_put('C'); uart_put('M');
    uart_put(type); uart_put(status);
    for (int i = 0; i < 4; i++) uart_put(len >> (8 * i));
    for (uint32_t i = 0; i < head_len; i++) { uart_put(h[i]); sum += h[i]; }
    for (uint32_t i = 0; i < data_len; i++) { uart_put(d[i]); sum += d[i]; }
    for (int i = 0; i < 4; i++) uart_put(sum >> (8 * i));
}

static void send_packet(uint8_t type, uint8_t status, const void *data, uint32_t len)
{
    send_packet2(type, status, data, len, 0, 0);
}

/* ---------- SCCB (camera control bus) ---------- */

#define SCL(v) (GPIOB->BSRR = (v) ? (1u << 10) : (1u << 26))
#define SDA(v) (GPIOC->BSRR = (v) ? (1u << 12) : (1u << 28))
#define SDA_IN() ((GPIOC->IDR >> 12) & 1)
#define T 10 /* us, about 50 kHz */

static void sccb_start(void)
{
    SDA(1); delay_us(T); SCL(1); delay_us(T);
    SDA(0); delay_us(T); SCL(0); delay_us(T);
}

static void sccb_stop(void)
{
    SDA(0); delay_us(T); SCL(1); delay_us(T); SDA(1); delay_us(T);
}

/* a line held low would look like a permanent acknowledge, so check first */
static int sccb_idle(void)
{
    SDA(1); SCL(1); delay_us(T);
    return ((GPIOB->IDR >> 10) & 1) && SDA_IN();
}

/* returns 1 if acknowledged */
static int sccb_send(uint8_t byte)
{
    for (int i = 7; i >= 0; i--) {
        SDA((byte >> i) & 1); delay_us(T);
        SCL(1); delay_us(T); SCL(0);
    }
    SDA(1); delay_us(T);
    SCL(1); delay_us(T);
    int ack = !SDA_IN();
    SCL(0); delay_us(T);
    return ack;
}

static uint8_t sccb_recv(void)
{
    uint8_t byte = 0;
    SDA(1);
    for (int i = 0; i < 8; i++) {
        delay_us(T); SCL(1); delay_us(T);
        byte = (byte << 1) | SDA_IN();
        SCL(0);
    }
    SDA(1); delay_us(T); SCL(1); delay_us(T); SCL(0); delay_us(T); /* NACK */
    return byte;
}

static int cam_write(uint8_t reg, uint8_t val)
{
    if (!sccb_idle()) return 0;
    sccb_start();
    int ok = sccb_send(CAM_ADDR << 1);
    ok &= sccb_send(reg);
    ok &= sccb_send(val);
    sccb_stop();
    delay_ms(1);
    return ok;
}

static int cam_read(uint8_t reg, uint8_t *val)
{
    *val = 0;
    if (!sccb_idle()) return 0;
    sccb_start();
    int ok = sccb_send(CAM_ADDR << 1);
    ok &= sccb_send(reg);
    sccb_stop();
    sccb_start();
    ok &= sccb_send((CAM_ADDR << 1) | 1);
    *val = sccb_recv();
    sccb_stop();
    return ok;
}

/* returns the number of writes that were not acknowledged (saturates at 255) */
static uint8_t cam_init(void)
{
    unsigned failed = 0;
    for (int i = 0; i < 9; i++) { SCL(0); delay_us(T); SCL(1); delay_us(T); }
    sccb_stop();
    if (!cam_write(0x12, 0x80)) failed++;
    delay_ms(100);
    for (unsigned i = 0; i < sizeof camera_regs / sizeof camera_regs[0]; i++)
        if (!cam_write(camera_regs[i].reg, camera_regs[i].val)) failed++;
    delay_ms(300); /* let exposure and white balance settle */
    return failed > 255 ? 255 : failed;
}

/* ---------- capture ---------- */

/* status: 0 ok, 1 no frame end (missing VSYNC/PCLK/HREF), 2 overrun, 3 sync error */
static uint8_t capture(uint32_t *bytes)
{
    DMA_Stream_TypeDef *s = DMA2_Stream1;

    DCMI->CR = 0;
    s->CR = 0;
    while (s->CR & DMA_SxCR_EN) { }
    DMA2->LIFCR = 0x3Du << 6;
    memset(frame, 0, sizeof frame);

    s->PAR = (uint32_t)&DCMI->DR;
    s->M0AR = (uint32_t)frame;
    s->NDTR = CAPTURE_BYTES / 4;
    s->FCR = DMA_SxFCR_DMDIS | DMA_SxFCR_FTH;
    s->CR = (1u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_PL | DMA_SxCR_MSIZE_1 |
            DMA_SxCR_PSIZE_1 | DMA_SxCR_MINC;
    s->CR |= DMA_SxCR_EN;

    DCMI->ICR = 0x1F;
    DCMI->CR = DCMI_CR_CM | dcmi_polarity(capture_pol); /* snapshot */
    DCMI->CR |= DCMI_CR_ENABLE;
    DCMI->CR |= DCMI_CR_CAPTURE;

    uint32_t start = ms;
    uint8_t status = 0;
    while (!(DCMI->RISR & DCMI_RIS_FRAME_RIS)) {
        if (ms - start > 3000) { status = 1; break; }
    }
    delay_ms(1); /* let the DMA drain the DCMI FIFO */
    if (DCMI->RISR & DCMI_RIS_OVR_RIS) status = 2;
    else if (DCMI->RISR & DCMI_RIS_ERR_RIS) status = 3;

    s->CR &= ~DMA_SxCR_EN; /* flushes the DMA FIFO */
    while (s->CR & DMA_SxCR_EN) { }
    *bytes = CAPTURE_BYTES - s->NDTR * 4;
    DCMI->CR = 0;
    return status;
}

static void dcmi_stats(uint8_t pol)
{
    struct { uint32_t lines, vsyncs, frames, overruns, errors, bytes; uint16_t len[300]; } r;
    memset(&r, 0, sizeof r);
    DMA_Stream_TypeDef *s = DMA2_Stream1;
    const uint32_t words = 16384;

    DCMI->CR = 0;
    s->CR = 0;
    while (s->CR & DMA_SxCR_EN) { }
    DMA2->LIFCR = 0x3Du << 6;
    s->PAR = (uint32_t)&DCMI->DR;
    s->M0AR = (uint32_t)frame;
    s->NDTR = words;
    s->FCR = 0; /* direct mode, so NDTR follows the data closely */
    s->CR = (1u << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_PL | DMA_SxCR_MSIZE_1 |
            DMA_SxCR_PSIZE_1 | DMA_SxCR_MINC | DMA_SxCR_CIRC;
    s->CR |= DMA_SxCR_EN;
    DCMI->ICR = 0x1F;
    DCMI->CR = dcmi_polarity(pol);
    DCMI->CR |= DCMI_CR_ENABLE;
    DCMI->CR |= DCMI_CR_CAPTURE;

    uint32_t start = ms, prev = words;
    while (ms - start < 1000) {
        uint32_t ris = DCMI->RISR;
        if (!ris) continue;
        DCMI->ICR = ris;
        if (ris & DCMI_RIS_VSYNC_RIS) r.vsyncs++;
        if (ris & DCMI_RIS_FRAME_RIS) r.frames++;
        if (ris & DCMI_RIS_OVR_RIS) r.overruns++;
        if (ris & DCMI_RIS_ERR_RIS) r.errors++;
        if (ris & DCMI_RIS_LINE_RIS) {
            uint32_t now = s->NDTR, n = ((prev - now) & (words - 1)) * 4;
            prev = now;
            if (r.lines < 300) r.len[r.lines] = n;
            r.lines++;
            r.bytes += n;
        }
    }
    DCMI->CR = 0;
    s->CR &= ~DMA_SxCR_EN;
    send_packet('d', 0, &r, sizeof r);
}

/* ---------- pin diagnostics ---------- */

/* order: VSYNC, HREF, PCLK, D0..D7, XCLK */
static uint32_t read_pins(void)
{
    uint32_t a = GPIOA->IDR, b = GPIOB->IDR, c = GPIOC->IDR;
    return ((b >> 7) & 1) | (((a >> 4) & 1) << 1) | (((a >> 6) & 1) << 2) |
           (((a >> 9) & 1) << 3) | (((c >> 7) & 1) << 4) | (((c >> 8) & 1) << 5) |
           (((c >> 9) & 1) << 6) | (((c >> 11) & 1) << 7) | (((b >> 6) & 1) << 8) |
           (((b >> 8) & 1) << 9) | (((b >> 9) & 1) << 10) | (((a >> 8) & 1) << 11);
}

static void probe(void)
{
    struct {
        uint32_t samples, seen_high, seen_low;
        uint32_t edges[12], high[12];
        uint32_t vsync_periods, href_in_periods;
    } r;
    memset(&r, 0, sizeof r);

    uint32_t prev = read_pins(), start = ms, href_count = 0;
    int in_period = 0;
    while (ms - start < 500) {
        uint32_t now = read_pins(), changed = now ^ prev;
        r.samples++;
        r.seen_high |= now;
        r.seen_low |= ~now & 0xFFF;
        for (int i = 0; i < 12; i++) {
            r.edges[i] += (changed >> i) & 1;
            r.high[i] += (now >> i) & 1;
        }
        if (changed & now & 2) href_count++;
        if (changed & now & 1) { /* rising VSYNC */
            if (in_period) { r.vsync_periods++; r.href_in_periods += href_count; }
            in_period = 1;
            href_count = 0;
        }
        prev = now;
    }
    send_packet('p', 0, &r, sizeof r);
}

/* A pin that follows the weak internal resistor is not driven by anything. */
static void pull_test(void)
{
    static const struct { GPIO_TypeDef *g; uint8_t pin; } pins[] = {
        {GPIOB, 7}, {GPIOA, 4}, {GPIOA, 6}, {GPIOA, 9}, {GPIOC, 7}, {GPIOC, 8}, {GPIOC, 9},
        {GPIOC, 11}, {GPIOB, 6}, {GPIOB, 8}, {GPIOB, 9}, {GPIOB, 10}, {GPIOC, 12},
    };
    uint16_t result[2] = {0, 0};
    for (unsigned i = 0; i < sizeof pins / sizeof pins[0]; i++) {
        GPIO_TypeDef *g = pins[i].g;
        int n = pins[i].pin;
        uint32_t moder = g->MODER, pupdr = g->PUPDR;
        g->MODER = moder & ~(3u << (2 * n));
        for (int pull = 0; pull < 2; pull++) { /* 0 = up, 1 = down */
            g->PUPDR = (pupdr & ~(3u << (2 * n))) | ((uint32_t)(pull + 1) << (2 * n));
            delay_ms(2);
            result[pull] |= ((g->IDR >> n) & 1) << i;
        }
        g->PUPDR = pupdr;
        g->MODER = moder;
    }
    send_packet('z', 0, result, sizeof result);
}

int main(void)
{
    clock_init();
    gpio_init();
    uart_init();
    delay_ms(100);
    uint8_t failed = cam_init();

    for (;;) {
        int cmd = uart_get(0);
        GPIOA->ODR ^= 1u << 5;
        if (cmd == 'i') {
            uint8_t info[8] = {0};
            int ok = cam_read(0x0A, &info[0]);
            ok &= cam_read(0x0B, &info[1]);
            ok &= cam_read(0x1C, &info[2]);
            ok &= cam_read(0x1D, &info[3]);
            info[4] = failed;
            info[5] = (GPIOB->IDR >> 10) & 1; /* idle SCL */
            info[6] = SDA_IN();               /* idle SDA */
            send_packet('i', !ok, info, sizeof info);
        } else if (cmd == 'I') {
            failed = cam_init();
            send_packet('I', failed != 0, &failed, 1);
        } else if (cmd == 'f') {
            uint32_t bytes = 0;
            uint8_t status = capture(&bytes);
            uint32_t n = bytes > FRAME_BYTES ? FRAME_BYTES : bytes;
            /* payload: u32 captured size, then up to one frame of pixels */
            send_packet2('f', status, &bytes, 4, frame, n);
        } else if (cmd == 'p') {
            probe();
        } else if (cmd == 't') {
            for (uint32_t i = 0; i < FRAME_BYTES; i++) ((uint8_t *)frame)[i] = i * 7 + (i >> 8);
            send_packet('t', 0, frame, FRAME_BYTES);
        } else if (cmd == 'v') {
            /* sample for 100 ms: percentage of high readings */
            uint32_t high = 0;
            for (int i = 0; i < 100; i++) { high += GPIOA->IDR & 1; delay_ms(1); }
            uint8_t pct = high;
            send_packet('v', 0, &pct, 1);
        } else if (cmd == 'z') {
            pull_test();
        } else if (cmd == 'd') {
            int pol = uart_get(100);
            if (pol >= 0) dcmi_stats(pol);
        } else if (cmd == 'P') {
            int pol = uart_get(100);
            if (pol >= 0) capture_pol = pol;
            send_packet('P', pol < 0, 0, 0);
        } else if (cmd == 'x') {
            int v = uart_get(100);
            if (v >= 0)
                GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~(3u << 16)) | ((uint32_t)(v & 3) << 16);
            send_packet('x', v < 0, 0, 0);
        } else if (cmd == 'r') {
            int reg = uart_get(100);
            uint8_t val = 0;
            int ok = reg >= 0 && cam_read(reg, &val);
            send_packet('r', !ok, &val, 1);
        } else if (cmd == 'w') {
            int reg = uart_get(100), val = uart_get(100);
            int ok = reg >= 0 && val >= 0 && cam_write(reg, val);
            send_packet('w', !ok, 0, 0);
        }
    }
}
