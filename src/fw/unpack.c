/*
 * frank-kickstart - the constants tools/pack.py compressed, into the PSRAM
 * (deflate, RFC 1951, one canonical-code bit at a time: 35 KB once a start)
 *
 * Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
 * https://rh1.tech
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <string.h>
#include "unpack.h"

typedef struct {
    const uint8_t *in, *in_end;
    uint8_t *out, *out_start, *out_end;
    uint32_t bits;
    int nbits;
    bool bad;
} inf_t;
typedef struct { uint16_t count[16], sym[288]; } code_t;

static uint32_t take(inf_t *s, int n) {
    while (s->nbits < n) {
        if (s->in == s->in_end) {
            s->bad = true;
            return 0;
        }
        s->bits |= (uint32_t)*s->in++ << s->nbits;
        s->nbits += 8;
    }
    const uint32_t v = s->bits & ((1u << n) - 1);
    s->bits >>= n, s->nbits -= n;
    return v;
}
static void make_code(code_t *c, const uint8_t *len, int n) {
    uint16_t at[16] = {0};
    memset(c, 0, sizeof *c);
    for (int i = 0; i < n; i++) c->count[len[i]]++;
    c->count[0] = 0;
    for (int i = 1; i < 15; i++) at[i + 1] = at[i] + c->count[i];
    for (int i = 0; i < n; i++)
        if (len[i]) c->sym[at[len[i]]++] = (uint16_t)i;
}
static int symbol(inf_t *s, const code_t *c) {
    int code = 0, first = 0, at = 0;
    for (int l = 1; l < 16 && !s->bad; l++) {
        code |= (int)take(s, 1);
        const int n = c->count[l];
        if (code - n < first) return c->sym[at + code - first];
        at += n, first = (first + n) << 1, code <<= 1;
    }
    s->bad = true;
    return 256;
}
static void codes(inf_t *s, const code_t *lit, const code_t *dist) {
    static const uint8_t lx[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
    for (int v; (v = symbol(s, lit)) != 256 && !s->bad;) {
        if (v < 256) {
            if (s->out == s->out_end) s->bad = true;
            else *s->out++ = (uint8_t)v;
            continue;
        }
        v -= 257;
        if (v >= 29) break;
        int len = 3;
        for (int i = 0; i < v; i++) len += 1 << lx[i];
        if (v == 28) len = 258;
        else len += (int)take(s, lx[v]);
        const int d = symbol(s, dist);
        if (d >= 30) break;
        const int x = d < 4 ? 0 : d / 2 - 1;
        const uint32_t back = (d < 4 ? (uint32_t)d : (2u + (d & 1)) << x) + 1 + take(s, x);
        if (back > (uint32_t)(s->out - s->out_start) || len > s->out_end - s->out) {
            s->bad = true;
            return;
        }
        for (; len; len--, s->out++) *s->out = s->out[-(int32_t)back];
    }
}
static bool inflate_one(const pack_t *p) {
    inf_t s = {p->from, p->from + p->packed, p->to, p->to, p->to + p->size, 0, 0, false};
    static code_t lit, dist;
    uint8_t len[320];
    bool last = false;
    while (!last && !s.bad) {
        last = take(&s, 1);
        const uint32_t type = take(&s, 2);
        if (type == 0) {
            s.bits = 0, s.nbits = 0;
            uint32_t n = take(&s, 16);
            take(&s, 16);
            while (n-- && !s.bad && s.out < s.out_end) *s.out++ = (uint8_t)take(&s, 8);
        } else if (type == 1) {
            for (int i = 0; i < 288; i++) len[i] = i < 144 ? 8 : i < 256 ? 9 : i < 280 ? 7 : 8;
            make_code(&lit, len, 288);
            memset(len, 5, 30);
            make_code(&dist, len, 30);
            codes(&s, &lit, &dist);
        } else if (type == 2) {
            static const uint8_t order[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
            const int nl = (int)take(&s, 5) + 257, nd = (int)take(&s, 5) + 1, nc = (int)take(&s, 4) + 4;
            memset(len, 0, sizeof len);
            for (int i = 0; i < nc; i++) len[order[i]] = (uint8_t)take(&s, 3);
            make_code(&lit, len, 19);
            for (int i = 0; i < nl + nd && !s.bad;) {
                const int v = symbol(&s, &lit);
                if (v < 16) {
                    len[i++] = (uint8_t)v;
                    continue;
                }
                const uint8_t was = v == 16 && i ? len[i - 1] : 0;
                int n = v == 16 ? 3 + (int)take(&s, 2) : v == 17 ? 3 + (int)take(&s, 3) : 11 + (int)take(&s, 7);
                while (n-- && i < nl + nd) len[i++] = was;
            }
            make_code(&lit, len, nl);
            make_code(&dist, len + nl, nd);
            codes(&s, &lit, &dist);
        } else s.bad = true;
    }
    return !s.bad && s.out == s.out_end;
}

bool unpack_all(void) {
    bool ok = true;
    for (int i = 0; i < npacks; i++) ok &= inflate_one(&packs[i]);
    return ok;
}
