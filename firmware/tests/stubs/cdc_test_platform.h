/* Host stand-ins for the CDC bridge's UART, GPIO and TinyUSB boundary. */
#ifndef PS_CDC_TEST_PLATFORM_H
#define PS_CDC_TEST_PLATFORM_H

#include <stdbool.h>
#include <stdint.h>

enum {
    GPIO_IN, GPIO_FUNC_UART, clk_peri, PROBE_UART_RX = 5, PROBE_UART_TX = 4,
    PROBE_UART_INTERFACE = 1, PROBE_UART_BAUDRATE = 115200,
    UART_UARTLCR_H_WLEN_LSB = 5, UART_UARTLCR_H_WLEN_BITS = 0x60,
    UART_UARTLCR_H_FEN_BITS = 0x10, UART_UARTLCR_H_STP2_BITS = 8,
    UART_UARTLCR_H_EPS_BITS = 4, UART_UARTLCR_H_PEN_BITS = 2,
    UART_UARTCR_RXE_BITS = 0x200, UART_UARTCR_TXE_BITS = 0x100, UART_UARTCR_UARTEN_BITS = 1,
    UART_UARTDMACR_TXDMAE_BITS = 2, UART_UARTDMACR_RXDMAE_BITS = 1,
    UART_UARTDR_OE_BITS = 0x800, UART_UARTDR_BE_BITS = 0x400,
    UART_UARTDR_PE_BITS = 0x200, UART_UARTDR_FE_BITS = 0x100,
};
#define UART_CLOCK_NUM(uart) clk_peri
#define PICO_UART_NO_DMACR_ENABLE 0

typedef struct { uint32_t cr, ibrd, fbrd, lcr_h, dmacr, dr; } uart_hw_t;
typedef struct {
    uint32_t bit_rate;
    uint8_t stop_bits, parity, data_bits;
} cdc_line_coding_t;

void gpio_init(unsigned pin);
void gpio_set_dir(unsigned pin, unsigned dir);
void gpio_disable_pulls(unsigned pin);
void gpio_set_function(unsigned pin, unsigned function);
uint32_t clock_get_hz(unsigned clock);
void hw_write_masked(uint32_t *reg, uint32_t value, uint32_t mask);
void uart_deinit(unsigned uart);
unsigned uart_get_reset_num(unsigned uart);
void unreset_block_num_wait_blocking(unsigned reset);
uart_hw_t *uart_get_hw(unsigned uart);
bool uart_is_readable(unsigned uart);
bool uart_is_writable(unsigned uart);
bool tud_mounted(void);
bool tud_suspended(void);
bool tud_cdc_connected(void);
void tud_cdc_read_flush(void);
bool tud_cdc_write_clear(void);
uint32_t tud_cdc_write_available(void);
uint32_t tud_cdc_write_char(char byte);
uint32_t tud_cdc_write_flush(void);
int32_t tud_cdc_read_char(void);
#endif
