#ifndef KSTUB_SLAB_H
#define KSTUB_SLAB_H
#include <linux/kernel.h>
#include <stdlib.h>
#include <string.h>
#define GFP_KERNEL 0
static inline void *kmalloc(size_t sz, int flags) { (void)flags; return calloc(1, sz ? sz : 1); }
static inline void *kzalloc(size_t sz, int flags) { return kmalloc(sz, flags); }
static inline void *devm_kzalloc(struct device *d, size_t sz, int flags) { (void)d; return kmalloc(sz, flags); }
static inline void kfree(void *p) { free(p); }
struct device;
#endif
