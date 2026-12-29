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
/* Like the kernel's sysfs_streq(): a single trailing newline is ignored. */
static inline bool sysfs_streq(const char *s1, const char *s2) {
  while (*s1 && *s1 == *s2) { s1++; s2++; }
  if (*s1 == *s2) return true;
  if (!*s1 && *s2 == '\n' && !s2[1]) return true;
  if (*s1 == '\n' && !s1[1] && !*s2) return true;
  return false;
}
#endif
