#ifndef KSTUB_DELAY_H
#define KSTUB_DELAY_H
#include <linux/kernel.h>
static inline void udelay(unsigned long us) { (void)us; }
static inline void usleep_range(unsigned long a, unsigned long b) { (void)a; (void)b; }
static inline void msleep(unsigned int ms) { (void)ms; }
static inline void mdelay(unsigned long ms) { (void)ms; }
#endif
