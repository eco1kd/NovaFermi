#ifndef KSTUB_IO_H
#define KSTUB_IO_H
/* In the host stubs ioread32/iowrite32 are backed by the fake BAR0 window
 * and declared in linux/pci.h. */
#include <linux/pci.h>
static inline void __iomem *ioremap(unsigned long offset, size_t size) {
  (void)offset; (void)size; return NULL;
}
#endif
