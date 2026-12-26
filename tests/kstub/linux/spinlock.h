#ifndef KSTUB_SPINLOCK_H
#define KSTUB_SPINLOCK_H
#include <linux/kernel.h>
typedef struct { int locked; } spinlock_t;
#define DEFINE_SPINLOCK(name) spinlock_t name = { 0 }
#define spin_lock_init(l) do { (l)->locked = 0; } while (0)
#define spin_lock_irqsave(l, flags) do { (void)(l); (flags) = 0; } while (0)
#define spin_unlock_irqrestore(l, flags) do { (void)(l); (void)(flags); } while (0)
#endif
