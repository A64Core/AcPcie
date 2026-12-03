/*
 * Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "AcPcieCore.hpp"

static void
testClampLastBus ()
{
  // 2 MiB ECAM covers buses 0..1 even when bus-range declares 0..255.
  assert (AcPcieCore::clampLastBus (0U, 255U, 0x200000ULL) == 1U);
  // 16 MiB ECAM starting at bus 4 covers buses 4..19.
  assert (AcPcieCore::clampLastBus (4U, 255U, 0x1000000ULL) == 19U);
  // Requested lastBus below ECAM capacity is preserved.
  assert (AcPcieCore::clampLastBus (0U, 3U, 0x1000000ULL) == 3U);
  // Tiny ECAM (< 1 MiB) clamps to firstBus.
  assert (AcPcieCore::clampLastBus (2U, 10U, 0x1000ULL) == 2U);
}

static void
testComputeEcamOffset ()
{
  uint64_t off = 0ULL;

  // Bus 0, Dev 0, Func 0, Reg 0x00 (standard config).
  assert (AcPcieCore::computeEcamOffset (0x00000000U, 0x00U, 0U, 1U, 0x200000ULL, 4U, &off));
  assert (off == 0x000000ULL);

  // Bus 1, Dev 0, Func 0, Reg 0x10 (BAR0).
  uint32_t b1d0f0 = (1U << 16);
  assert (AcPcieCore::computeEcamOffset (b1d0f0, 0x10U, 0U, 1U, 0x200000ULL, 4U, &off));
  assert (off == 0x100010ULL);

  // Extended config register 0xA34: extReg=0xA in bits [27:24], offset=0x34.
  uint32_t extSpace = (0xAU << 24) | (1U << 16) | (3U << 11) | (2U << 8);
  assert (AcPcieCore::computeEcamOffset (extSpace, 0x34U, 0U, 1U, 0x200000ULL, 4U, &off));
  assert (off == ((1ULL << 20) | (3ULL << 15) | (2ULL << 12) | 0xA34ULL));

  // Bus out of range must fail.
  assert (!AcPcieCore::computeEcamOffset ((2U << 16), 0x00U, 0U, 1U, 0x200000ULL, 4U, &off));

  // Access crossing 4 KiB function boundary must fail.
  uint32_t endExt = (0xFU << 24);
  assert (!AcPcieCore::computeEcamOffset (endExt, 0xFEU, 0U, 1U, 0x200000ULL, 4U, &off));
  assert (AcPcieCore::computeEcamOffset (endExt, 0xFCU, 0U, 1U, 0x200000ULL, 4U, &off));
  assert (off == 0xFFCU);
}

static void
testParseArm64PciRanges ()
{
  uint8_t buf[28 * 3];
  memset (buf, 0, sizeof (buf));

  // Entry 0: I/O space
  AcPcieCore::encodeArm64PciRange (buf + 0U, 0x01000000U, 0x00000000ULL, 0x10000000ULL, 0x00100000ULL);
  // Entry 1: 32-bit non-prefetchable MMIO
  AcPcieCore::encodeArm64PciRange (buf + 28U, 0x02000000U, 0x20000000ULL, 0x1F000000ULL, 0x01000000ULL);
  // Entry 2: 64-bit prefetchable MMIO
  AcPcieCore::encodeArm64PciRange (buf + 56U, 0x43000000U, 0x800000000ULL, 0x7FF000000ULL, 0x10000000ULL);

  AcPcieCore::PciRangeEntry entries[AcPcieCore::kMaxRanges];
  uint32_t count = AcPcieCore::parseArm64PciRanges (buf, sizeof (buf), entries, AcPcieCore::kMaxRanges);
  assert (count == 3U);

  assert ((entries[0].kind == AcPcieCore::kRangeIo) && (entries[0].length == 0x100000ULL));
  assert ((entries[1].kind == AcPcieCore::kRangeMem32) && !entries[1].prefetchable &&
          (entries[1].pciAddr == 0x20000000ULL) && (entries[1].cpuAddr == 0x1F000000ULL) &&
          (entries[1].length == 0x1000000ULL));
  assert ((entries[2].kind == AcPcieCore::kRangeMemPref) && entries[2].prefetchable &&
          (entries[2].pciAddr == 0x800000000ULL) && (entries[2].length == 0x10000000ULL));
}

static void
testInterruptMapAndResolution ()
{
  // 1. 4-entry 6-cell AIC interrupt-map (96 bytes = 4 x 24B, tests 96B disambiguation vs 3 x 32B).
  uint8_t aicMap[96];
  memset (aicMap, 0, sizeof (aicMap));
  const uint32_t expectedSpis[4] = {100U, 101U, 102U, 103U};
  for (uint32_t i = 0U; i < 4U; i++) {
    uint8_t *e = aicMap + (i * 24U);
    AcPcieCore::writeLe32 (e + 0U, 0U);
    AcPcieCore::writeLe32 (e + 12U, i + 1U);
    AcPcieCore::writeLe32 (e + 16U, 2U); // AIC phandle
    AcPcieCore::writeLe32 (e + 20U, expectedSpis[i]);
  }

  AcPcieCore::InterruptMapEntry parsed[AcPcieCore::kMaxInterruptMap];
  uint32_t                      count =
    AcPcieCore::parseInterruptMap (aicMap, sizeof (aicMap), 0U, 0x7U, parsed, AcPcieCore::kMaxInterruptMap);
  assert (count == 4U);
  for (uint32_t i = 0U; i < 4U; i++) {
    assert ((parsed[i].pin == (i + 1U)) && (parsed[i].spi == expectedSpis[i]));
  }

  const uint32_t emptyPins[4] = {0U, 0U, 0U, 0U};
  const bool     noPins[4]    = {false, false, false, false};
  uint32_t       spi          = 0U;
  assert (AcPcieCore::resolveLegacyIrq (0U, 0U, false, parsed, count, emptyPins, noPins, &spi));
  assert (spi == 100U);
  assert (AcPcieCore::resolveLegacyIrq (0U, 2U, false, parsed, count, emptyPins, noPins, &spi));
  assert (spi == 102U);

  // 2. 8-cell GIC interrupt-map (1 entry = 32 bytes, device 2 INTA -> SPI 48).
  uint8_t gicMap[32];
  memset (gicMap, 0, sizeof (gicMap));
  AcPcieCore::writeLe32 (gicMap + 0U, 2U << 11);
  AcPcieCore::writeLe32 (gicMap + 12U, 1U);
  AcPcieCore::writeLe32 (gicMap + 16U, 1U);
  AcPcieCore::writeLe32 (gicMap + 20U, 0U);
  AcPcieCore::writeLe32 (gicMap + 24U, 48U);
  AcPcieCore::writeLe32 (gicMap + 28U, 4U);

  count = AcPcieCore::parseInterruptMap (gicMap, sizeof (gicMap), 0xF800U, 0x7U, parsed, AcPcieCore::kMaxInterruptMap);
  assert (count == 1U);
  assert ((parsed[0].device == 2U) && (parsed[0].pin == 1U) && (parsed[0].spi == 48U));
  assert (AcPcieCore::resolveLegacyIrq (2U, 0U, true, parsed, count, emptyPins, noPins, &spi));
  assert (spi == 48U);

  // 3. Direct 4-pin fallback with PCI swizzle (dev 1, INTA -> index 1).
  const uint32_t hostPins[4] = {200U, 201U, 202U, 203U};
  const bool     hasPins[4]  = {true, true, true, true};
  assert (AcPcieCore::resolveLegacyIrq (1U, 0U, true, nullptr, 0U, hostPins, hasPins, &spi));
  assert (spi == 201U);
}

static void
testDecodeBridgeMemWindow ()
{
  uint64_t base = 0ULL;
  uint64_t len  = 0ULL;

  // Base=0x20000000, Limit=0x200FFFFF -> 1 MiB.
  assert (AcPcieCore::decodeBridgeMemWindow (0x20002000U, &base, &len));
  assert ((base == 0x20000000ULL) && (len == 0x00100000ULL));

  // Base=0x21000000, Limit=0x21FFFFFF -> 16 MiB.
  assert (AcPcieCore::decodeBridgeMemWindow (0x21F02100U, &base, &len));
  assert ((base == 0x21000000ULL) && (len == 0x01000000ULL));

  // Closed window (limit < base).
  assert (!AcPcieCore::decodeBridgeMemWindow (0x0000FFF0U, &base, &len));
}

int
main ()
{
  testClampLastBus ();
  testComputeEcamOffset ();
  testParseArm64PciRanges ();
  testInterruptMapAndResolution ();
  testDecodeBridgeMemWindow ();
  printf ("AcPcieTest: PASS\n");
  return 0;
}
