#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

static void out_char(char *buf, size_t max, size_t *pos, char c) {
    if (*pos + 1U < max) {
        buf[*pos] = c;
    }
    (*pos)++;
}

static void out_str(char *buf, size_t max, size_t *pos, const char *s, int width, char pad) {
    if (!s) s = "(null)";
    int len = 0;
    while (s[len]) len++;
    while (len < width) {
        out_char(buf, max, pos, pad);
        width--;
    }
    for (int i = 0; i < len; i++) {
        out_char(buf, max, pos, s[i]);
    }
}

static void out_uint(char *buf, size_t max, size_t *pos, unsigned long v, unsigned base, bool upper, int width, char pad) {
    char tmp[16];
    int n = 0;
    const char *digits = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    if (v == 0UL) {
        tmp[n++] = '0';
    } else {
        while (v > 0UL && n < 16) {
            tmp[n++] = digits[v % base];
            v /= base;
        }
    }
    while (n < width) {
        tmp[n++] = pad;
    }
    while (n > 0) {
        out_char(buf, max, pos, tmp[--n]);
    }
}

int __wrap_vsnprintf(char *buf, size_t max, const char *fmt, va_list ap) {
    size_t pos = 0U;
    if (!buf || max == 0U) return 0;

    for (const char *p = fmt; *p != '\0'; p++) {
        if (*p != '%') {
            out_char(buf, max, &pos, *p);
            continue;
        }
        p++;
        char pad = ' ';
        if (*p == '0') {
            pad = '0';
            p++;
        }
        int width = 0;
        while (*p >= '0' && *p <= '9') {
            width = width * 10 + (*p - '0');
            p++;
        }
        bool is_long = false;
        if (*p == 'l') {
            is_long = true;
            p++;
        }
        switch (*p) {
            case 'c': {
                char c = (char)va_arg(ap, int);
                out_char(buf, max, &pos, c);
                break;
            }
            case 's': {
                const char *s = va_arg(ap, const char *);
                out_str(buf, max, &pos, s, width, ' ');
                break;
            }
            case 'd':
            case 'i': {
                long v = is_long ? va_arg(ap, long) : (long)va_arg(ap, int);
                if (v < 0) {
                    out_char(buf, max, &pos, '-');
                    out_uint(buf, max, &pos, (unsigned long)(-v), 10U, false, (width > 0) ? (width - 1) : 0, pad);
                } else {
                    out_uint(buf, max, &pos, (unsigned long)v, 10U, false, width, pad);
                }
                break;
            }
            case 'u': {
                unsigned long v = is_long ? va_arg(ap, unsigned long) : (unsigned long)va_arg(ap, unsigned int);
                out_uint(buf, max, &pos, v, 10U, false, width, pad);
                break;
            }
            case 'x':
            case 'X': {
                unsigned long v = is_long ? va_arg(ap, unsigned long) : (unsigned long)va_arg(ap, unsigned int);
                out_uint(buf, max, &pos, v, 16U, (*p == 'X'), width, pad);
                break;
            }
            case '%':
                out_char(buf, max, &pos, '%');
                break;
            default:
                out_char(buf, max, &pos, '%');
                out_char(buf, max, &pos, *p);
                break;
        }
    }
    buf[(pos < max) ? pos : (max - 1U)] = '\0';
    return (int)pos;
}

int __wrap_snprintf(char *buf, size_t max, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    int r = __wrap_vsnprintf(buf, max, fmt, ap);
    va_end(ap);
    return r;
}
