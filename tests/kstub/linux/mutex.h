#ifndef KSTUB_MUTEX_H
#define KSTUB_MUTEX_H
#include <linux/kernel.h>
struct mutex { int depth; unsigned long locks; unsigned long unlocks; };
#define DEFINE_MUTEX(x) struct mutex x = { 0, 0, 0 }
static inline void mutex_init(struct mutex *m) { m->depth = 0; m->locks = 0; m->unlocks = 0; }
static inline void mutex_lock(struct mutex *m) { m->locks++; m->depth++; }
static inline void mutex_unlock(struct mutex *m) { m->unlocks++; m->depth--; }
#endif
