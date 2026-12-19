/* memcpy/memset/strlen for -nostdlib builds (the compiler may emit calls to them). */
#include <stddef.h>

void *memcpy(void *d, const void *s, size_t n)
{
    char *dp = d;
    const char *sp = s;
    while (n--) {
        *dp++ = *sp++;
    }
    return d;
}

void *memset(void *d, int c, size_t n)
{
    char *dp = d;
    while (n--) {
        *dp++ = (char)c;
    }
    return d;
}

size_t strlen(const char *s)
{
    const char *p = s;
    while (*p) {
        p++;
    }
    return (size_t)(p - s);
}
