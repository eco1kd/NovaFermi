#ifndef KSTUB_I2C_H
#define KSTUB_I2C_H
#include <linux/kernel.h>
#include <linux/device.h>
#include <linux/module.h>
struct i2c_msg { u16 addr; u16 flags; u16 len; u8 *buf; };
#define I2C_M_RD 0x0001
#define I2C_FUNC_I2C 0x0001
#define I2C_FUNC_SMBUS_EMUL 0x0002
#define I2C_CLASS_HWMON 0x0001
struct i2c_adapter;
struct i2c_algorithm {
  int (*master_xfer)(struct i2c_adapter *adap, struct i2c_msg *msgs, int num);
  u32 (*functionality)(struct i2c_adapter *adap);
};
struct i2c_adapter {
  struct module *owner;
  const struct i2c_algorithm *algo;
  unsigned int class;
  struct device dev;
  char name[48];
  void *algo_data;
  unsigned long timeout;
};
static inline void *i2c_get_adapdata(const struct i2c_adapter *a) { return a->algo_data; }
static inline void i2c_set_adapdata(struct i2c_adapter *a, void *d) { a->algo_data = d; }
static inline int i2c_add_adapter(struct i2c_adapter *a) { (void)a; return 0; }
static inline void i2c_del_adapter(struct i2c_adapter *a) { (void)a; }
#endif
