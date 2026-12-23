/*
 * frank-kickstart - small stand-ins for what newlib would bring
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * https://rh1.tech
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <stdarg.h>
#include <stdio.h>

/* frank_storage's "put PATH SIZE" is all that asks for it, with "%u": newlib's
 * takes 16 KB (every conversion, floating point too) of the launcher's 256 */
int sscanf(const char *s, const char *fmt, ...) {
    if (fmt[0] != '%' || fmt[1] != 'u') return 0;
    while (*s == ' ') s++;
    if (*s < '0' || *s > '9') return 0;
    unsigned v = 0;
    for (; *s >= '0' && *s <= '9'; s++) v = v * 10 + (unsigned)(*s - '0');
    va_list a;
    va_start(a, fmt);
    *va_arg(a, unsigned *) = v;
    va_end(a);
    return 1;
}
