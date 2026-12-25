#ifndef KSTUB_IRQFLAGS_H
#define KSTUB_IRQFLAGS_H
/* Host test stub: interrupt state is meaningless without hardware, the
 * flags value only has to exist and be restorable. */
typedef unsigned long irq_flags_t;
#define local_irq_save(flags) do { (flags) = 0; } while (0)
#define local_irq_restore(flags) do { (void)(flags); } while (0)
#define local_irq_disable() do { } while (0)
#define local_irq_enable() do { } while (0)
#endif
