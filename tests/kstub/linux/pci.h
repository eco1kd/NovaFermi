#ifndef KSTUB_PCI_H
#define KSTUB_PCI_H
#include <linux/kernel.h>
#include <linux/device.h>
#include <linux/module.h>
typedef unsigned long long resource_size_t;
typedef enum {
  PCI_D0, PCI_D1, PCI_D2, PCI_D3hot, PCI_D3cold
} pci_power_t;
struct pci_device_id {
  u32 vendor, device;
  u32 subvendor, subdevice;
  u32 class, class_mask;
  unsigned long driver_data;
};
#define PCI_DEVICE(v, d) .vendor = (v), .device = (d)
struct pci_dev {
  struct device dev;
  u16 vendor, device, revision;
  unsigned int class;
  unsigned int bus;
  unsigned int devfn;
  unsigned long bar_len[2];
  void *rom;
  size_t rom_len;
};
struct pci_driver {
  const char *name;
  struct device_driver driver;
  const struct pci_device_id *id_table;
  int (*probe)(struct pci_dev *, const struct pci_device_id *);
  void (*remove)(struct pci_dev *);
  void (*shutdown)(struct pci_dev *);
};
#define to_pci_dev(d) container_of(d, struct pci_dev, dev)
static inline void *pci_get_drvdata(struct pci_dev *p) { return p->dev.driver_data; }
static inline void pci_set_drvdata(struct pci_dev *p, void *d) { p->dev.driver_data = d; }
static inline const char *pci_name(struct pci_dev *p) { (void)p; return "0000:01:00.0"; }
/* I/O accessors backed by the test harness fake register window. */
extern u32 nv_test_rd32(const void *addr);
extern void nv_test_wr32(void *addr, u32 val);
static inline u32 ioread32(const volatile void *addr) {
  return nv_test_rd32((const void *)addr);
}
static inline void iowrite32(u32 val, volatile void *addr) {
  nv_test_wr32((void *)addr, val);
}
static inline void memcpy_fromio(void *dst, const volatile void *src, size_t n) { memcpy(dst, (const void *)src, n); }
static inline void iounmap(void *p) { (void)p; }
int nv_stub_pci_enable_device(struct pci_dev *p);
int nv_stub_pci_request_regions(struct pci_dev *p, const char *n);
void nv_stub_pci_release_regions(struct pci_dev *p);
int nv_stub_pci_request_region(struct pci_dev *p, int bar, const char *n);
void nv_stub_pci_release_region(struct pci_dev *p, int bar);
void nv_stub_pci_set_master(struct pci_dev *p);
resource_size_t nv_stub_pci_resource_len(struct pci_dev *p, int bar);
void *nv_stub_pci_ioremap_bar(struct pci_dev *p, int bar);
void *nv_stub_pci_map_rom(struct pci_dev *p, size_t *len);
void nv_stub_pci_unmap_rom(struct pci_dev *p, void *rom);
int nv_stub_pci_register_driver(struct pci_driver *d);
void nv_stub_pci_unregister_driver(struct pci_driver *d);
void nv_stub_pci_disable_device(struct pci_dev *p);
static inline int pci_save_state(struct pci_dev *p) { (void)p; return 0; }
static inline int pci_restore_state(struct pci_dev *p) { (void)p; return 0; }
static inline void pci_clear_master(struct pci_dev *p) { (void)p; }
static inline int pci_set_power_state(struct pci_dev *p, pci_power_t s) { (void)p; (void)s; return 0; }
#define pci_enable_device(p) nv_stub_pci_enable_device(p)
#define pci_request_regions(p, n) nv_stub_pci_request_regions(p, n)
#define pci_release_regions(p) nv_stub_pci_release_regions(p)
#define pci_request_region(p, b, n) nv_stub_pci_request_region(p, b, n)
#define pci_release_region(p, b) nv_stub_pci_release_region(p, b)
#define pci_set_master(p) nv_stub_pci_set_master(p)
#define pci_resource_len(p, b) nv_stub_pci_resource_len(p, b)
#define pci_ioremap_bar(p, b) nv_stub_pci_ioremap_bar(p, b)
#define pci_map_rom(p, l) nv_stub_pci_map_rom(p, l)
#define pci_unmap_rom(p, r) nv_stub_pci_unmap_rom(p, r)
#define pci_register_driver(d) nv_stub_pci_register_driver(d)
#define pci_unregister_driver(d) nv_stub_pci_unregister_driver(d)
#define pci_disable_device(p) nv_stub_pci_disable_device(p)
#endif
