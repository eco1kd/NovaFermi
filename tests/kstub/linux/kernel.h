#ifndef KSTUB_KERNEL_H
#define KSTUB_KERNEL_H
#include <linux/types.h>
#include <linux/errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <stdbool.h>
#define __init
#define __exit
#define __user
#define __packed
#define likely(x) (x)
#define unlikely(x) (x)
#define EXPORT_SYMBOL_GPL(x)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#ifndef BIT
#define BIT(n) (1UL << (n))
#endif
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define clamp(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
#define DIV_ROUND_CLOSEST(x, d) (((x) + ((d) / 2)) / (d))
static inline unsigned long msecs_to_jiffies(unsigned int ms) { return (unsigned long)ms; }
#define min_t(type, a, b) ((type)(a) < (type)(b) ? (type)(a) : (type)(b))
#define max_t(type, a, b) ((type)(a) > (type)(b) ? (type)(a) : (type)(b))
#define KERN_INFO ""
#define DUMP_PREFIX_OFFSET 0
#define print_hex_dump(level, prefix, pfx, row, grp, buf, len, ascii) do { (void)(level); (void)(prefix); (void)(pfx); (void)(row); (void)(grp); (void)(buf); (void)(len); (void)(ascii); } while (0)
#ifndef BUILD_BUG_ON
#define BUILD_BUG_ON(x) ((void)sizeof(char[1 - 2 * !!(x)]))
#endif
#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))
#define pr_info(fmt, ...) fprintf(stderr, fmt, ##__VA_ARGS__)
#define pr_warn(fmt, ...) fprintf(stderr, fmt, ##__VA_ARGS__)
#define pr_err(fmt, ...) fprintf(stderr, fmt, ##__VA_ARGS__)
#define pr_emerg(fmt, ...) fprintf(stderr, fmt, ##__VA_ARGS__)
#define pr_debug(fmt, ...) do {} while (0)
#define pr_info_ratelimited(fmt, ...) fprintf(stderr, fmt, ##__VA_ARGS__)
#define pr_warn_ratelimited(fmt, ...) fprintf(stderr, fmt, ##__VA_ARGS__)
#define pr_err_ratelimited(fmt, ...) fprintf(stderr, fmt, ##__VA_ARGS__)
#define pr_warn_once(fmt, ...) do { static int _once; if (!_once) { _once = 1; fprintf(stderr, fmt, ##__VA_ARGS__); } } while (0)
static inline int scnprintf(char *buf, size_t size, const char *fmt, ...) {
  va_list ap; int r;
  va_start(ap, fmt);
  r = vsnprintf(buf, size, fmt, ap);
  va_end(ap);
  if (r < 0) return 0;
  return (size_t)r >= size ? (int)size - 1 : r;
}
static inline int kstrtou32(const char *s, unsigned int base, u32 *res) {
  char *end; unsigned long v;
  if (!s) return -EINVAL;
  v = strtoul(s, &end, base);
  if (end == s) return -EINVAL;
  while (*end == '\n' || *end == ' ' || *end == '\t') end++;
  if (*end) return -EINVAL;
  *res = (u32)v; return 0;
}
static inline int kstrtouint(const char *s, unsigned int base, unsigned int *res) {
  u32 v; int r = kstrtou32(s, base, &v);
  if (!r) *res = v;
  return r;
}
static inline int kstrtou8(const char *s, unsigned int base, u8 *res) {
  u32 v; int r = kstrtou32(s, base, &v);
  if (!r) { if (v > 0xff) return -ERANGE; *res = (u8)v; }
  return r;
}
static inline int kstrtobool(const char *s, bool *res) {
  if (!s) return -EINVAL;
  if (!strcmp(s, "1") || !strcmp(s, "y") || !strcmp(s, "Y") ||
      !strcmp(s, "on") || !strcmp(s, "true") || !strcmp(s, "true\n")) {
    *res = true; return 0;
  }
  if (!strcmp(s, "0") || !strcmp(s, "n") || !strcmp(s, "N") ||
      !strcmp(s, "off") || !strcmp(s, "false") || !strcmp(s, "false\n")) {
    *res = false; return 0;
  }
  return -EINVAL;
}
#ifndef __maybe_unused
#define __maybe_unused __attribute__((unused))
#endif
#ifndef __always_unused
#define __always_unused __attribute__((unused))
#endif
#ifndef __printf
#define __printf(a, b) __attribute__((format(printf, a, b)))
#endif
#endif
