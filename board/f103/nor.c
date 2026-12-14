#include "board.h"
#include "pins.h"
static void select_flash(bool selected) {
    pin_write(TRAIL_F103_PROFILE.nor_select,
              trail_wiring_output_level(TRAIL_F103_PROFILE.nor_select_active_high, selected));
}
static bool wait_flag(unsigned mask, bool high) {
    uint32_t start = micros();
    while (((SPI2->SR & mask) != 0) != high)
        if (micros() - start > TRAIL_F103_PROFILE.nor_transfer_timeout_us)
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
    select_flash(true);
    bool ok = transfer(cmd, 0);
    if (address != UINT32_MAX)
        for (int byte = TRAIL_F103_PROFILE.nor_address_bytes - 1; ok && byte >= 0; --byte)
            ok = transfer(address >> (byte * 8), 0);
    for (unsigned i = 0; ok && i < n; i++)
        ok = transfer(src ? src[i] : 255, dst ? dst + i : 0);
    ok = ok && wait_flag(SPI_SR_BSY, false);
    select_flash(false);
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
    return ready(TRAIL_F103_PROFILE.nor_write_enable_timeout_ms) &&
           transaction(6, UINT32_MAX, 0, 0, 0) && transaction(5, UINT32_MAX, 0, &status, 1) &&
           (status & 2);
}
bool nor_start(void) {
    __HAL_RCC_SPI2_CLK_ENABLE();
    select_flash(false);
    pin_write(TRAIL_F103_PROFILE.nor_other_select,
              trail_wiring_output_level(TRAIL_F103_PROFILE.nor_other_select_active_high, false));
    pins(TRAIL_F103_PROFILE.nor_other_select.port, TRAIL_F103_PROFILE.nor_other_select.pin,
         GPIO_MODE_OUTPUT_PP, GPIO_NOPULL);
    pins(TRAIL_F103_PROFILE.nor_select.port, TRAIL_F103_PROFILE.nor_select.pin, GPIO_MODE_OUTPUT_PP,
         GPIO_NOPULL);
    pins(TRAIL_F103_PROFILE.nor_clock.port, TRAIL_F103_PROFILE.nor_clock.pin, GPIO_MODE_AF_PP,
         GPIO_NOPULL);
    pins(TRAIL_F103_PROFILE.nor_mosi.port, TRAIL_F103_PROFILE.nor_mosi.pin, GPIO_MODE_AF_PP,
         GPIO_NOPULL);
    pins(TRAIL_F103_PROFILE.nor_miso.port, TRAIL_F103_PROFILE.nor_miso.pin, GPIO_MODE_INPUT,
         TRAIL_F103_PROFILE.nor_miso_pull);
    SPI2->CR1 = TRAIL_F103_PROFILE.nor_spi_cr1;
    uint8_t id[3];
    if (!ready(TRAIL_F103_PROFILE.nor_start_timeout_ms) || !transaction(0x9f, UINT32_MAX, 0, id, 3))
        return false;
    diagnostics.flash_id = (id[0] << 16) | (id[1] << 8) | id[2];
    return id[0] && id[0] != 255 && id[2] == TRAIL_F103_PROFILE.nor_capacity_id;
}
bool nor_read(uint32_t addr, void *dst, unsigned n) {
    if (n && !dst)
        return false;
    return addr < TRAIL_F103_PROFILE.nor_capacity_bytes &&
           n <= TRAIL_F103_PROFILE.nor_capacity_bytes - addr && transaction(3, addr, 0, dst, n);
}
bool nor_program(uint32_t addr, const void *src, unsigned n) {
    if (!src)
        return false;
    return addr < TRAIL_F103_PROFILE.nor_capacity_bytes && n &&
           n <= TRAIL_F103_PROFILE.nor_page_bytes - addr % TRAIL_F103_PROFILE.nor_page_bytes &&
           enable() && transaction(2, addr, src, 0, n) &&
           ready(TRAIL_F103_PROFILE.nor_program_timeout_ms);
}
bool nor_erase(uint32_t addr, unsigned n) {
    return addr < TRAIL_F103_PROFILE.nor_capacity_bytes &&
           (n == TRAIL_F103_PROFILE.nor_sector_bytes || n == TRAIL_F103_PROFILE.nor_block_bytes) &&
           !(addr % n) && enable() &&
           transaction(n == TRAIL_F103_PROFILE.nor_sector_bytes ? 0x20 : 0xd8, addr, 0, 0, 0) &&
           ready(TRAIL_F103_PROFILE.nor_erase_timeout_ms);
}
