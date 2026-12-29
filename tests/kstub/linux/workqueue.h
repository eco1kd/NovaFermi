#ifndef KSTUB_WORKQUEUE_H
#define KSTUB_WORKQUEUE_H
#include <linux/kernel.h>
/* Host stub: no real scheduling.  Tests call the governor tick directly; the
 * stub only records whether work is queued so start/stop can be verified. */
struct work_struct { int dummy; };
struct delayed_work {
  struct work_struct work;
  void (*fn)(struct work_struct *);
  int pending;
  unsigned long last_delay;
  unsigned long cancels;
};
#define to_delayed_work(w) container_of(w, struct delayed_work, work)
#define INIT_DELAYED_WORK(dw, f) do { \
  (dw)->fn = (f); (dw)->pending = 0; (dw)->last_delay = 0; (dw)->cancels = 0; \
} while (0)
static inline bool schedule_delayed_work(struct delayed_work *dw,
                                         unsigned long delay) {
  bool was = dw->pending;

  dw->pending = 1;
  dw->last_delay = delay;
  return !was;
}
static inline bool cancel_delayed_work_sync(struct delayed_work *dw) {
  bool was = dw->pending;

  dw->pending = 0;
  dw->cancels++;
  return was;
}
#endif
