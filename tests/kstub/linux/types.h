#ifndef KSTUB_TYPES_H
#define KSTUB_TYPES_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32;
typedef int8_t s8; typedef int16_t s16; typedef int32_t s32;
/* The kernel uses the int-ll64 layout on all architectures, so s64/u64 are
 * "long long" there; the stub mirrors that (otherwise "%lld" with an s64
 * argument produces a false format warning on LP64 hosts). */
typedef unsigned long long u64;
typedef signed long long s64;
typedef unsigned int uint;
typedef unsigned short umode_t;
#ifndef __iomem
#define __iomem
#endif
#endif
