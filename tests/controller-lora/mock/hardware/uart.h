#ifndef MOCK_HARDWARE_UART_H
#define MOCK_HARDWARE_UART_H
#include <stdbool.h>

typedef unsigned int uint;
typedef struct { int unused; } uart_inst_t;
extern uart_inst_t *uart1;
enum { UART_PARITY_NONE, GPIO_FUNC_UART };

void uart_init(uart_inst_t *uart, uint baud);
void gpio_set_function(uint pin, uint function);
void uart_set_format(uart_inst_t *uart, uint bits, uint stops, uint parity);
void uart_set_fifo_enabled(uart_inst_t *uart, bool enabled);
void uart_puts(uart_inst_t *uart, const char *text);
bool uart_is_readable(uart_inst_t *uart);
char uart_getc(uart_inst_t *uart);
#endif
