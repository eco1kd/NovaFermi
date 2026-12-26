#ifndef KSTUB_DEVICE_H
#define KSTUB_DEVICE_H
#include <stdio.h>
#include <linux/kernel.h>
#include <sys/types.h>
struct kobject { int dummy; };
struct device { struct kobject kobj; void *driver_data; struct device *parent; const char *name; };
struct attribute { const char *name; umode_t mode; };
struct device_attribute {
  struct attribute attr;
  ssize_t (*show)(struct device *dev, struct device_attribute *attr, char *buf);
  ssize_t (*store)(struct device *dev, struct device_attribute *attr, const char *buf, size_t count);
};
struct attribute_group { const char *name; struct attribute **attrs; };
struct dev_pm_ops {
  int (*suspend)(struct device *dev);
  int (*resume)(struct device *dev);
};
struct device_driver { const char *name; const struct dev_pm_ops *pm; const struct attribute_group **dev_groups; };
static inline void *dev_get_drvdata(const struct device *d) { return d->driver_data; }
static inline void dev_set_drvdata(struct device *d, void *p) { d->driver_data = p; }
#define DEVICE_ATTR_RO(_name) struct device_attribute dev_attr_##_name = { .attr = { #_name, 0444 }, .show = _name##_show }
#define DEVICE_ATTR_RW(_name) struct device_attribute dev_attr_##_name = { .attr = { #_name, 0644 }, .show = _name##_show, .store = _name##_store }
/* The kernel's sysfs_emit() only accepts the page-aligned start of the
 * buffer and warns (returning 0) otherwise; sysfs_emit_at() takes the
 * running offset.  The stub reproduces that rule so a misuse is caught by
 * the tests instead of only showing up as a WARN + truncated file on a real
 * kernel. */
static inline int kstub_sysfs_page_aligned(const void *p) { return ((unsigned long)p & 4095) == 0; }
static inline ssize_t sysfs_emit(char *buf, const char *fmt, ...) {
  va_list ap; int r;
  if (!kstub_sysfs_page_aligned(buf)) { fprintf(stderr, "sysfs_emit: buffer not page aligned\n"); return 0; }
  va_start(ap, fmt); r = vsnprintf(buf, 4096, fmt, ap); va_end(ap); return r < 0 ? 0 : r;
}
static inline ssize_t sysfs_emit_at(char *buf, int offset, const char *fmt, ...) {
  va_list ap; int r;
  if (!kstub_sysfs_page_aligned(buf)) { fprintf(stderr, "sysfs_emit_at: buffer not page aligned\n"); return 0; }
  if (offset < 0 || offset >= 4096) { fprintf(stderr, "sysfs_emit_at: offset out of range\n"); return 0; }
  va_start(ap, fmt); r = vsnprintf(buf + offset, 4096 - offset, fmt, ap); va_end(ap); return r < 0 ? 0 : r;
}
static inline int sysfs_create_group(struct kobject *k, const struct attribute_group *g) { (void)k; (void)g; return 0; }
static inline void sysfs_remove_group(struct kobject *k, const struct attribute_group *g) { (void)k; (void)g; }
static inline int devm_device_add_group(struct device *dev, const struct attribute_group *grp) { (void)dev; (void)grp; return 0; }
#endif
