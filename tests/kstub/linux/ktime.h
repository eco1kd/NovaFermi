#ifndef KSTUB_KTIME_H
#define KSTUB_KTIME_H
#include <linux/kernel.h>
typedef long long ktime_t;
static inline ktime_t ktime_get(void) { return 0; }
static inline ktime_t ktime_add_ms(ktime_t t, unsigned int ms) {
  return t + (ktime_t)ms;
}
static inline bool ktime_after(ktime_t a, ktime_t b) { return a > b; }
#endif
