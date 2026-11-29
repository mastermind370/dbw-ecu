/* ramstat.h - stack high-water mark by "stack painting".
 * At boot the free RAM between the end of static data and the stack is
 * filled with 0xA5. ram_free_min() counts how many painted bytes were never
 * overwritten = worst-case free RAM observed so far. Returns 0 on the host. */
#ifndef DBW_RAMSTAT_H
#define DBW_RAMSTAT_H

#include <stdint.h>

void     ram_paint(void);
uint16_t ram_free_min(void);

#endif
