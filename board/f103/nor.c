#include "board.h"
#include "pins.h"
#define SELECT (GPIOB->BRR = 1 << 12)
#define RELEASE (GPIOB->BSRR = 1 << 12)
static bool wait_flag(unsigned mask, bool high) {
    uint32_t start = micros();
    while (((SPI2->SR & mask) != 0) != high)
        if (micros() - start > 500)
            return false;
    return true;
}
static bool transfer(uint8_t value, uint8_t *out) {
    if (!wait_flag(SPI_SR_TXE, true))
        return false;
    SPI2->DR = value;
    if (!wait_flag(SPI_SR_RXNE, true))
        return false;
    uint8_t received = SPI2->DR;
    if (out)
        *out = received;
    return true;
}
static bool transaction(unsigned cmd, uint32_t address, const uint8_t *src, uint8_t *dst,
                        unsigned n) {
    SELECT;
    bool ok = transfer(cmd, 0);
    if (address != UINT32_MAX)
        for (int bit = 16; ok && bit >= 0; bit -= 8)
            ok = transfer(address >> bit, 0);
    for (unsigned i = 0; ok && i < n; i++)
        ok = transfer(src ? src[i] : 255, dst ? dst + i : 0);
    ok = ok && wait_flag(SPI_SR_BSY, false);
    RELEASE;
    return ok;
}
static bool ready(unsigned timeout) {
    uint8_t status;
    unsigned start = millis();
    do {
        if (!transaction(5, UINT32_MAX, 0, &status, 1))
            return false;
        if (!(status & 1))
            return true;
    } while (millis() - start < timeout);
    return false;
}
static bool enable(void) {
    uint8_t status;
    return ready(20) && transaction(6, UINT32_MAX, 0, 0, 0) &&
           transaction(5, UINT32_MAX, 0, &status, 1) && (status & 2);
}
bool nor_start(void) {
    __HAL_RCC_SPI2_CLK_ENABLE();
    RELEASE;
    GPIOG->BSRR = 1 << 7;
    pins(GPIOG, 1 << 7, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
    pins(GPIOB, 1 << 12, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
    pins(GPIOB, 0xa000, GPIO_MODE_AF_PP, GPIO_NOPULL);
    pins(GPIOB, 1 << 14, GPIO_MODE_INPUT, GPIO_PULLUP);
    SPI2->CR1 = SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_MSTR | SPI_CR1_BR_0 | SPI_CR1_SPE;
    uint8_t id[3];
    if (!ready(5000) || !transaction(0x9f, UINT32_MAX, 0, id, 3))
        return false;
    diagnostics.flash_id = (id[0] << 16) | (id[1] << 8) | id[2];
    return id[0] && id[0] != 255 && id[2] == 0x18;
}
bool nor_read(uint32_t addr, void *dst, unsigned n) {
    return addr < 0x1000000 && n <= 0x1000000 - addr && transaction(3, addr, 0, dst, n);
}
bool nor_program(uint32_t addr, const void *src, unsigned n) {
    return addr < 0x1000000 && n && n <= 256 - addr % 256 && enable() &&
           transaction(2, addr, src, 0, n) && ready(10);
}
bool nor_erase(uint32_t addr, unsigned n) {
    return addr < 0x1000000 && (n == 4096 || n == 65536) && !(addr % n) && enable() &&
           transaction(n == 4096 ? 0x20 : 0xd8, addr, 0, 0, 0) && ready(5000);
}
