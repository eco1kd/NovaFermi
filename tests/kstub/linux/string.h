#ifndef KSTUB_STRING_H
#define KSTUB_STRING_H
#include <string.h>
#include <linux/kernel.h>
static inline size_t strscpy(char *dst, const char *src, size_t n) {
  size_t i; if (!n) return 0;
  for (i = 0; i + 1 < n && src[i]; i++) dst[i] = src[i];
  dst[i] = 0;
  return i;
}
#endif
