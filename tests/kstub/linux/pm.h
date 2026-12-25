#ifndef KSTUB_PM_H
#define KSTUB_PM_H
/* Device power-management callbacks (dev_pm_ops) are declared in device.h. */
#include <linux/device.h>
#define DEFINE_SIMPLE_DEV_PM_OPS(name, suspend_fn, resume_fn) \
  const struct dev_pm_ops name = { \
    .suspend = suspend_fn, .resume = resume_fn \
  }
#endif
