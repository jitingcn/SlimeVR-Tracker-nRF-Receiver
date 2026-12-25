#ifndef SLIMENRF_RECEIVER_CONSOLE_H
#define SLIMENRF_RECEIVER_CONSOLE_H

#include <stddef.h>

#if defined(CONFIG_CONSOLE_INPUT_MAX_LINE_LEN)
#define CONSOLE_LINE_MAX_LEN CONFIG_CONSOLE_INPUT_MAX_LINE_LEN
#else
#define CONSOLE_LINE_MAX_LEN 128
#endif

void console_serial_start(void);
/* DTR close: discard incomplete input, retaining accepted complete commands. */
void console_serial_close(void);
/* USB teardown: also invalidate queued and dequeued commands not yet admitted. */
void console_serial_stop(void);
int console_submit_line(const char *line, size_t len);
void console_print_banner(void);

#endif
