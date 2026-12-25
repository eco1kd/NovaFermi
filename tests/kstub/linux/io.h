#ifndef KSTUB_IO_H
#define KSTUB_IO_H
/* In the host stubs ioread32/iowrite32 are backed by the fake BAR0 window
 * and declared in linux/pci.h. */
#include <linux/pci.h>
#endif
