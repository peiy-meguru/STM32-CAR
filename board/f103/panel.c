#include "board.h"
#include "pins.h"
// Adjacent halfword addresses straddle the RS address-line transition.
#define COMMAND (*(volatile uint16_t *)0x6c0007feUL)
#define DATA (*(volatile uint16_t *)0x6c000800UL)
static unsigned width, height;
static uint16_t probe(unsigned cmd, unsigned index) {
    COMMAND = cmd;
    for (unsigned i = 0; i < 4; ++i)
        diagnostics.probe[index + i] = DATA;
    return ((diagnostics.probe[index + 2] & 255) << 8) | (diagnostics.probe[index + 3] & 255);
}
static void set(unsigned reg, unsigned value) {
    COMMAND = reg;
    DATA = value;
}
bool panel_start(unsigned orientation) {
    GPIOB->BRR = 1;
    pins(GPIOB, 1, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
    __HAL_RCC_FSMC_CLK_ENABLE();
    pins(GPIOD, 0xc733, GPIO_MODE_AF_PP, GPIO_NOPULL);
    pins(GPIOE, 0xff80, GPIO_MODE_AF_PP, GPIO_NOPULL);
    pins(GPIOG, 0x1001, GPIO_MODE_AF_PP, GPIO_NOPULL);
    // Bank 1 / NE4 uses the fourth pair of control and timing registers.
    FSMC_Bank1->BTCR[6] = 0;
    FSMC_Bank1->BTCR[7] = 4 | (15 << 8);
    FSMC_Bank1->BTCR[6] = (1 << 12) | (1 << 4) | 1;
    HAL_Delay(125);
    uint16_t id = probe(0xd3, 0), alternate = probe(4, 4);
    if (id != 0x9341 && id != 0x7789)
        id = alternate;
    diagnostics.detected_id = id;
    if (id == 0x8552)
        id = 0x7789;
    if (id != 0x9341 && id != 0x7789)
        return false;
    diagnostics.driver_id = id;
    COMMAND = 1;
    HAL_Delay(150);
    COMMAND = 0x11;
    HAL_Delay(125);
    if (id == 0x9341) {
        set(0xc0, 0x23);
        set(0xc1, 0x10);
        COMMAND = 0xc5;
        DATA = 0x3e;
        DATA = 0x28;
        COMMAND = 0x20;
    } else {
        set(0xbb, 0x19);
        set(0xc6, 0x0f);
        COMMAND = 0x21;
    }
    // MADCTL: scan directions and X/Y exchange, plus BGR. COLMOD selects RGB565.
    const unsigned mirror[] = {0x40, 0x20, 0x80, 0xe0};
    set(0x36, mirror[orientation % 4] | 8);
    set(0x3a, 0x55);
    width = orientation % 2 ? 320 : 240;
    height = 560 - width;
    COMMAND = 0x29;
    HAL_Delay(20);
    pixels(0, 0, width, height, 0);
    return true;
}
void backlight(void) {
    GPIOB->BSRR = 1;
}
static void bounds(unsigned reg, unsigned start, unsigned length) {
    unsigned end = start + length - 1;
    COMMAND = reg;
    DATA = start >> 8;
    DATA = start & 255;
    DATA = end >> 8;
    DATA = end & 255;
}
void pixels(unsigned x, unsigned y, unsigned w, unsigned h, uint16_t rgb) {
    if (x >= width || y >= height || !w || !h)
        return;
    if (w > width - x)
        w = width - x;
    if (h > height - y)
        h = height - y;
    bounds(0x2a, x, w);
    bounds(0x2b, y, h);
    COMMAND = 0x2c;
    for (unsigned i = 0; i < w * h; i++)
        DATA = rgb;
}
