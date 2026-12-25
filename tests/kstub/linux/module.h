#ifndef KSTUB_MODULE_H
#define KSTUB_MODULE_H
#include <linux/kernel.h>
struct module { int dummy; };
#define THIS_MODULE ((struct module *)0)
#define module_param_named(a, b, c, d)
#define MODULE_PARM_DESC(a, b)
#define MODULE_LICENSE(a)
#define MODULE_AUTHOR(a)
#define MODULE_DESCRIPTION(a)
#define MODULE_VERSION(a)
#define MODULE_DEVICE_TABLE(a, b)
#define module_init(fn) int (*nv_stub_module_init)(void) __attribute__((unused)) = fn
#define module_exit(fn) void (*nv_stub_module_exit)(void) __attribute__((unused)) = fn
#endif
