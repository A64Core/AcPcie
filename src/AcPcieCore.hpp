/*
 * Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace AcPcieCore {

static constexpr uint32_t kMaxRanges       = 16U;
static constexpr uint32_t kMaxInterruptMap = 32U;
static constexpr uint32_t kNumIntxPins     = 4U;

enum RangeKind : uint8_t {
  kRangeIo      = 1U,
  kRangeMem32   = 2U,
  kRangeMem64   = 3U,
  kRangeMemPref = 4U,
};

struct PciRangeEntry {
  uint32_t  pciHi;
  uint64_t  pciAddr;
  uint64_t  cpuAddr;
  uint64_t  length;
  RangeKind kind;
  bool      prefetchable;
};

struct InterruptMapEntry {
  uint8_t  device;
  uint8_t  pin; // 1..4 (INTA..INTD)
  uint32_t spi;
};

static inline uint32_t
readLe32 (const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint64_t
readLe64 (const uint8_t *p)
{
  return (uint64_t)readLe32 (p) | ((uint64_t)readLe32 (p + 4U) << 32);
}

static inline void
writeLe32 (uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
  p[2] = (uint8_t)((v >> 16) & 0xFFU);
  p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static inline void
writeLe64 (uint8_t *p, uint64_t v)
{
  writeLe32 (p, (uint32_t)(v & 0xFFFFFFFFULL));
  writeLe32 (p + 4U, (uint32_t)(v >> 32));
}

/*
 * Clamp lastBus against the mapped ECAM aperture size (1 MiB per bus) so
 * config cycles never spill past the ECAM window into adjacent MMIO/IO space.
 */
static inline uint8_t
clampLastBus (uint8_t firstBus, uint8_t requestedLastBus, uint64_t ecamSize)
{
  if (ecamSize < 0x100000ULL) {
    return firstBus;
  }

  uint64_t maxBuses = ecamSize >> 20;
  uint64_t maxLast  = (uint64_t)firstBus + (maxBuses - 1ULL);
  if (maxLast > 0xFFULL) {
    maxLast = 0xFFULL;
  }

  uint8_t clamped = requestedLastBus;
  if (clamped < firstBus) {
    clamped = firstBus;
  }
  if ((uint64_t)clamped > maxLast) {
    clamped = (uint8_t)maxLast;
  }
  return clamped;
}

/*
 * Compute a bounds-checked ECAM byte offset from an IOKit IOPCIAddressSpace
 * (32-bit packed bits) and 8-bit register offset. Extended PCIe register bits
 * [11:8] live in spaceBits[27:24] (IOPCIAddressSpace::es.registerNumExtended).
 */
static inline bool
computeEcamOffset (uint32_t spaceBits, uint8_t offset, uint8_t firstBus, uint8_t lastBus, uint64_t ecamSize,
                   uint32_t accessWidth, uint64_t *offsetOut)
{
  if ((offsetOut == nullptr) || (accessWidth == 0U)) {
    return false;
  }

  uint32_t bus    = (spaceBits >> 16) & 0xFFU;
  uint32_t dev    = (spaceBits >> 11) & 0x1FU;
  uint32_t func   = (spaceBits >> 8) & 0x07U;
  uint32_t extReg = (spaceBits >> 24) & 0x0FU;
  uint32_t reg12  = (extReg << 8) | (uint32_t)offset;

  if ((bus < firstBus) || (bus > lastBus)) {
    return false;
  }

  if ((reg12 + accessWidth) > 0x1000U) {
    return false;
  }

  uint64_t relBus = (uint64_t)(bus - firstBus);
  uint64_t off    = (relBus << 20) | ((uint64_t)dev << 15) | ((uint64_t)func << 12) | (uint64_t)reg12;
  if ((off + accessWidth) > ecamSize) {
    return false;
  }

  *offsetOut = off;
  return true;
}

/*
 * Parse ARM64 Apple ADT 7-cell PCI ranges property:
 *   [0]    pciHi   (u32 space/flags)
 *   [1..2] pciAddr (le64: pciLo, pciMid)
 *   [3..4] cpuAddr (le64: cpuLo, cpuHi, parent-bus relative)
 *   [5..6] length  (le64: sizeLo, sizeHi)
 */
static inline uint32_t
parseArm64PciRanges (const uint8_t *bytes, size_t byteLen, PciRangeEntry *out, uint32_t maxOut)
{
  if ((bytes == nullptr) || (out == nullptr) || (maxOut == 0U)) {
    return 0U;
  }

  uint32_t count = 0U;
  for (size_t off = 0U; (off + 28U <= byteLen) && (count < maxOut); off += 28U) {
    uint32_t pciHi   = readLe32 (bytes + off + 0U);
    uint64_t pciAddr = readLe64 (bytes + off + 4U);
    uint64_t cpuAddr = readLe64 (bytes + off + 12U);
    uint64_t length  = readLe64 (bytes + off + 20U);
    uint32_t space   = (pciHi >> 24) & 0x03U;
    bool     pref    = ((pciHi & 0x40000000U) != 0U);

    if (length == 0ULL) {
      continue;
    }

    RangeKind kind;
    if (space == 1U) {
      kind = kRangeIo;
    } else if (space == 2U) {
      kind = pref ? kRangeMemPref : kRangeMem32;
    } else if (space == 3U) {
      kind = pref ? kRangeMemPref : kRangeMem64;
    } else {
      continue;
    }

    out[count].pciHi        = pciHi;
    out[count].pciAddr      = pciAddr;
    out[count].cpuAddr      = cpuAddr;
    out[count].length       = length;
    out[count].kind         = kind;
    out[count].prefetchable = pref;
    count++;
  }

  return count;
}

/*
 * Encode a single 7-cell ARM64 Apple ADT PCI range entry (28 bytes).
 */
static inline void
encodeArm64PciRange (uint8_t out[28], uint32_t pciHi, uint64_t pciAddr, uint64_t armIoCpuAddr, uint64_t length)
{
  writeLe32 (out + 0U, pciHi);
  writeLe64 (out + 4U, pciAddr);
  writeLe64 (out + 12U, armIoCpuAddr);
  writeLe64 (out + 20U, length);
}

/*
 * Parse PCI interrupt-map in either 6-cell AIC format (24 bytes/entry:
 * devCell, 0, 0, pin, phandle, spi) or 8-cell GIC format (32 bytes/entry:
 * devCell, 0, 0, pin, phandle, gicType, spi, flags).
 */
static inline uint32_t
parseInterruptMap (const uint8_t *bytes, size_t byteLen, uint32_t devMask, uint32_t pinMask, InterruptMapEntry *out,
                   uint32_t maxOut)
{
  if ((bytes == nullptr) || (out == nullptr) || (maxOut == 0U)) {
    return 0U;
  }

  size_t stride = 0U;
  bool   isGic3 = false;
  if ((byteLen >= 24U) && ((byteLen % 24U) == 0U) && ((byteLen % 32U) != 0U)) {
    stride = 24U;
    isGic3 = false;
  } else if ((byteLen >= 32U) && ((byteLen % 32U) == 0U)) {
    // Disambiguate 96-byte (4x24 vs 3x32): in 24-byte AIC format, entry[1] cell 1 and 2 are 0
    // and pin at byte 36 is 1..4; in 32-byte GIC format, pin at byte 44 is 1..4.
    if ((byteLen % 24U) == 0U) {
      uint32_t pinAt24 = readLe32 (bytes + 24U + 12U);
      uint32_t pinAt32 = readLe32 (bytes + 32U + 12U);
      if ((pinAt24 >= 1U) && (pinAt24 <= 4U) && !((pinAt32 >= 1U) && (pinAt32 <= 4U))) {
        stride = 24U;
        isGic3 = false;
      } else {
        stride = 32U;
        isGic3 = true;
      }
    } else {
      stride = 32U;
      isGic3 = true;
    }
  } else {
    return 0U;
  }

  uint32_t count = 0U;
  for (size_t off = 0U; (off + stride <= byteLen) && (count < maxOut); off += stride) {
    uint32_t devCell = readLe32 (bytes + off + 0U) & devMask;
    uint32_t pinCell = readLe32 (bytes + off + 12U) & pinMask;
    uint32_t spi     = isGic3 ? readLe32 (bytes + off + 24U) : readLe32 (bytes + off + 20U);

    if ((pinCell < 1U) || (pinCell > 4U)) {
      continue;
    }

    out[count].device = (uint8_t)((devCell >> 11) & 0x1FU);
    out[count].pin    = (uint8_t)pinCell;
    out[count].spi    = spi;
    count++;
  }

  return count;
}

/*
 * Resolve a PCI legacy INTx vector (pin0 = 0..3 for INTA..INTD) to a platform
 * interrupt number (SPI) using interrupt-map first, then standard PCI swizzle
 * against the 4-pin host table.
 */
static inline bool
resolveLegacyIrq (uint32_t devNum, uint32_t pin0, bool matchDevInMap, const InterruptMapEntry *map, uint32_t mapCount,
                  const uint32_t pinSpis[kNumIntxPins], const bool hasPinSpi[kNumIntxPins], uint32_t *spiOut)
{
  if ((spiOut == nullptr) || (pin0 >= kNumIntxPins)) {
    return false;
  }

  uint8_t wantPin = (uint8_t)(pin0 + 1U);
  uint8_t wantDev = (uint8_t)(devNum & 0x1FU);

  // 1. Exact (device, pin) match in interrupt-map.
  for (uint32_t i = 0U; i < mapCount; i++) {
    if ((map[i].pin == wantPin) && (!matchDevInMap || (map[i].device == wantDev))) {
      *spiOut = map[i].spi;
      return true;
    }
  }

  // 2. Swizzled pin fallback in interrupt-map (covers downstream devices behind a Root Port).
  uint8_t swizzledPin = (uint8_t)(((devNum + pin0) & 3U) + 1U);
  for (uint32_t i = 0U; i < mapCount; i++) {
    if (map[i].pin == swizzledPin) {
      *spiOut = map[i].spi;
      return true;
    }
  }

  // 3. Direct 4-pin host interrupt table (from provider's AIC interrupts property).
  uint32_t swizzledIdx = (devNum + pin0) & 3U;
  if (hasPinSpi[swizzledIdx]) {
    *spiOut = pinSpis[swizzledIdx];
    return true;
  }
  if (hasPinSpi[0]) {
    *spiOut = pinSpis[0];
    return true;
  }

  return false;
}

/*
 * Decode a Type 1 PCI-to-PCI bridge Memory Base/Limit register (offset 0x20)
 * into a 32-bit [base, length] window. Returns false if the window is closed.
 */
static inline bool
decodeBridgeMemWindow (uint32_t memBaseLimitReg, uint64_t *baseOut, uint64_t *lenOut)
{
  uint64_t base  = ((uint64_t)(memBaseLimitReg & 0xFFF0U)) << 16;
  uint64_t limit = (((uint64_t)((memBaseLimitReg >> 16) & 0xFFF0U)) << 16) | 0xFFFFFULL;
  if ((base == 0ULL) || (limit < base)) {
    return false;
  }

  *baseOut = base;
  *lenOut  = (limit - base) + 1ULL;
  return true;
}

} // namespace AcPcieCore
