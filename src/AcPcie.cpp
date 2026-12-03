/*
 * Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <IOKit/pci/IOPCIDevice.h>

#include "AcPcieCore.hpp"
#include "IOPCIHostBridge.hpp"

class AcPcie : public IOPCIHostBridge {
OSDeclareDefaultStructors (AcPcie)

  public : virtual bool init (OSDictionary *propTable) override;
  virtual void       free (void) override;
  virtual IOService *probe (IOService *provider, SInt32 *score) override;
  virtual bool       configure (IOService *provider) override;
  virtual bool       start (IOService *provider) override;
  virtual void       stop (IOService *provider) override;

  virtual IODeviceMemory   *ioDeviceMemory (void) override;
  virtual UInt8             firstBusNum (void) override;
  virtual UInt8             lastBusNum (void) override;
  virtual IOPCIAddressSpace getBridgeSpace (void) override;

  virtual UInt32 configRead32 (IOPCIAddressSpace space, UInt8 offset) override;
  virtual void   configWrite32 (IOPCIAddressSpace space, UInt8 offset, UInt32 data) override;
  virtual UInt16 configRead16 (IOPCIAddressSpace space, UInt8 offset) override;
  virtual void   configWrite16 (IOPCIAddressSpace space, UInt8 offset, UInt16 data) override;
  virtual UInt8  configRead8 (IOPCIAddressSpace space, UInt8 offset) override;
  virtual void   configWrite8 (IOPCIAddressSpace space, UInt8 offset, UInt8 data) override;

  virtual bool     publishNub (IOPCIDevice *nub, UInt32 index) override;
  virtual IOReturn callPlatformFunction (const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2,
                                         void *param3, void *param4) override;

protected:
  virtual IOReturn setLinkSpeed (tIOPCILinkSpeed linkSpeed, bool retrain) override;
  virtual IOReturn getLinkSpeed (tIOPCILinkSpeed *linkSpeed) override;

private:
  IOMemoryMap      *mEcamMap                             = nullptr;
  volatile uint8_t *mEcamBase                            = nullptr;
  uint64_t          mEcamPhys                            = 0ULL;
  uint64_t          mEcamSize                            = 0ULL;
  uint8_t           mFirstBus                            = 0U;
  uint8_t           mLastBus                             = 0U;
  uint32_t          mRangeCount                          = 0U;
  uint32_t          mInterruptMapCount                   = 0U;
  bool              mMatchDevInMap                       = false;
  bool              mBuiltIn                             = true;
  uint32_t          mPinSpis[AcPcieCore::kNumIntxPins]   = {};
  bool              mHasPinSpi[AcPcieCore::kNumIntxPins] = {};

  AcPcieCore::InterruptMapEntry mInterruptMap[AcPcieCore::kMaxInterruptMap] = {};

  const OSSymbol *mInterruptControllerName = nullptr;
  const OSSymbol *mResolvePciIrqSym        = nullptr;
  const OSSymbol *mSetDeviceIrqsSym        = nullptr;
  IONotifier     *mDevicePublishNotifier   = nullptr;

  bool        configureRanges (IOService *provider);
  bool        synthesizeFallbackRange (IOService *provider);
  void        configureInterrupts (IOService *provider);
  void        clearSmmuGbpaAbort (IOService *provider);
  uint64_t    readArmIoSocBase (IOService *provider) const;
  bool        attachInterruptsToNub (IOService *nub, const uint32_t *vectors, uint32_t count);
  void        markNubBuiltIn (IOService *nub) const;
  void        markSubtreeBuiltIn (void);
  bool        isDescendantOfSelf (IORegistryEntry *entry) const;
  static bool onPciDevicePublished (void *target, void *refCon, IOService *newService, IONotifier *notifier);
};

#define super IOPCIHostBridge
OSDefineMetaClassAndStructors (AcPcie, IOPCIHostBridge)

  bool AcPcie::init (OSDictionary *propTable)
{
  if (!super::init (propTable)) {
    return false;
  }

  mResolvePciIrqSym = OSSymbol::withCStringNoCopy ("ResolvePCIInterrupt");
  mSetDeviceIrqsSym = OSSymbol::withCStringNoCopy ("SetDeviceInterrupts");
  return (mResolvePciIrqSym != nullptr) && (mSetDeviceIrqsSym != nullptr);
}

void
AcPcie::free (void)
{
  if (mEcamMap != nullptr) {
    mEcamMap->release ();
    mEcamMap  = nullptr;
    mEcamBase = nullptr;
    mEcamSize = 0ULL;
  }

  if (mDevicePublishNotifier != nullptr) {
    mDevicePublishNotifier->remove ();
    mDevicePublishNotifier = nullptr;
  }

  OSSafeReleaseNULL (mInterruptControllerName);
  OSSafeReleaseNULL (mResolvePciIrqSym);
  OSSafeReleaseNULL (mSetDeviceIrqsSym);

  super::free ();
}

IOService *
AcPcie::probe (IOService *provider, SInt32 *score)
{
  return super::probe (provider, score);
}

uint64_t
AcPcie::readArmIoSocBase (IOService *provider) const
{
  IORegistryEntry *parent = provider->copyParentEntry (gIODTPlane);
  if (parent == nullptr) {
    return 0ULL;
  }

  uint64_t socBase    = 0ULL;
  OSData  *rangesData = OSDynamicCast (OSData, parent->getProperty ("ranges"));
  if ((rangesData != nullptr) && (rangesData->getLength () >= 16U)) {
    const uint8_t *bytes = reinterpret_cast<const uint8_t *> (rangesData->getBytesNoCopy ());
    socBase              = AcPcieCore::readLe64 (bytes + 8U);
  }

  parent->release ();
  return socBase;
}

bool
AcPcie::synthesizeFallbackRange (IOService *provider)
{
  IOPCIAddressSpace rpSpace;
  rpSpace.bits = ((uint32_t)mFirstBus) << 16;

  uint32_t vidDid = configRead32 (rpSpace, 0x00U);
  if ((vidDid == 0xFFFFFFFFU) || (vidDid == 0x00000000U)) {
    return false;
  }

  uint8_t headerType = configRead8 (rpSpace, 0x0EU) & 0x7FU;
  if (headerType != 0x01U) {
    return false;
  }

  uint32_t memBaseLimit = configRead32 (rpSpace, 0x20U);
  uint64_t winBase      = 0ULL;
  uint64_t winLen       = 0ULL;
  if (!AcPcieCore::decodeBridgeMemWindow (memBaseLimit, &winBase, &winLen)) {
    return false;
  }

  uint64_t winEnd = winBase + winLen;

  // Include Root Port BAR0 if firmware assigned one adjacent to the memory window.
  uint32_t bar0Lo = configRead32 (rpSpace, 0x10U);
  if ((bar0Lo != 0U) && (bar0Lo != 0xFFFFFFFFU) && ((bar0Lo & 1U) == 0U)) {
    uint64_t bar0Base = (uint64_t)(bar0Lo & 0xFFFFFFF0U);
    if ((bar0Lo & 0x6U) == 0x4U) {
      bar0Base |= ((uint64_t)configRead32 (rpSpace, 0x14U)) << 32;
    }
    if ((bar0Base >= 0x100000ULL) && (bar0Base < 0x100000000ULL)) {
      uint64_t bar0End = bar0Base + 0x100000ULL;
      if (bar0Base < winBase) {
        winBase = bar0Base;
      }
      if (bar0End > winEnd) {
        winEnd = bar0End;
      }
      winLen = winEnd - winBase;
    }
  }

  uint64_t socBase   = readArmIoSocBase (provider);
  uint64_t armIoAddr = (winBase >= socBase) ? (winBase - socBase) : 0ULL;
  uint8_t  rangeBuf[28];
  AcPcieCore::encodeArm64PciRange (rangeBuf, 0x02000000U, winBase, armIoAddr, winLen);

  OSData *rangeProp = OSData::withBytes (rangeBuf, sizeof (rangeBuf));
  if (rangeProp != nullptr) {
    provider->setProperty ("ranges", rangeProp);
    rangeProp->release ();
  }

  if (addBridgeMemoryRange (winBase, winLen, true)) {
    mRangeCount++;
    IOLog ("AcPcie: synthesized fallback MEM32 range pci=0x%llx len=0x%llx (socBase=0x%llx)\n",
           (unsigned long long)winBase, (unsigned long long)winLen, (unsigned long long)socBase);
    return true;
  }

  return false;
}

bool
AcPcie::configureRanges (IOService *provider)
{
  // Ensure ARM64 PCI DT cell counts exist on provider before IODTResolveAddressCell runs.
  if (provider->getProperty ("#address-cells") == nullptr) {
    uint32_t addrCells = 3U;
    OSData  *d         = OSData::withBytes (&addrCells, sizeof (addrCells));
    if (d != nullptr) {
      provider->setProperty ("#address-cells", d);
      d->release ();
    }
  }
  if (provider->getProperty ("#size-cells") == nullptr) {
    uint32_t sizeCells = 2U;
    OSData  *d         = OSData::withBytes (&sizeCells, sizeof (sizeCells));
    if (d != nullptr) {
      provider->setProperty ("#size-cells", d);
      d->release ();
    }
  }

  OSData *rangesData = OSDynamicCast (OSData, provider->getProperty ("ranges"));
  if ((rangesData == nullptr) || (rangesData->getLength () < 28U)) {
    return synthesizeFallbackRange (provider);
  }

  AcPcieCore::PciRangeEntry entries[AcPcieCore::kMaxRanges];
  const uint8_t            *bytes = reinterpret_cast<const uint8_t *> (rangesData->getBytesNoCopy ());
  uint32_t count = AcPcieCore::parseArm64PciRanges (bytes, rangesData->getLength (), entries, AcPcieCore::kMaxRanges);

  for (uint32_t i = 0U; i < count; i++) {
    const AcPcieCore::PciRangeEntry &e = entries[i];
    if (e.kind == AcPcieCore::kRangeIo) {
      if (addBridgeIORange (e.pciAddr, e.length)) {
        mRangeCount++;
      }
    } else if (e.kind == AcPcieCore::kRangeMemPref) {
      if (addBridgePrefetchableMemoryRange (e.pciAddr, e.length)) {
        mRangeCount++;
      }
    } else {
      if (addBridgeMemoryRange (e.pciAddr, e.length, true)) {
        mRangeCount++;
      }
    }
  }

  return (mRangeCount > 0U);
}

void
AcPcie::configureInterrupts (IOService *provider)
{
  // 1. Discover the platform interrupt controller symbol (vAIC / AppleInterruptController).
  OSArray *controllers = OSDynamicCast (OSArray, provider->getProperty (gIOInterruptControllersKey));
  if ((controllers != nullptr) && (controllers->getCount () > 0U)) {
    const OSSymbol *sym = OSDynamicCast (OSSymbol, controllers->getObject (0U));
    if (sym != nullptr) {
      sym->retain ();
      OSSafeReleaseNULL (mInterruptControllerName);
      mInterruptControllerName = sym;
    }
  }

  if (mInterruptControllerName == nullptr) {
    IORegistryEntry *aicNode = IORegistryEntry::fromPath ("/arm-io/aic", gIODTPlane);
    if (aicNode != nullptr) {
      OSString *ctrlStr = OSDynamicCast (OSString, aicNode->getProperty ("InterruptControllerName"));
      if (ctrlStr == nullptr) {
        ctrlStr = OSDynamicCast (OSString, aicNode->getProperty ("IOInterruptControllerName"));
      }
      if (ctrlStr != nullptr) {
        mInterruptControllerName = OSSymbol::withString (ctrlStr);
      }
      aicNode->release ();
    }
  }

  if (mInterruptControllerName == nullptr) {
    mInterruptControllerName = OSSymbol::withCStringNoCopy ("AppleInterruptController");
  }

  // 2. Capture direct 4-pin SPIs from provider's resolved IOInterruptSpecifiers (or raw interrupts).
  OSArray *specs = OSDynamicCast (OSArray, provider->getProperty (gIOInterruptSpecifiersKey));
  if (specs != nullptr) {
    uint32_t specCount = specs->getCount ();
    if (specCount > AcPcieCore::kNumIntxPins) {
      specCount = AcPcieCore::kNumIntxPins;
    }
    for (uint32_t i = 0U; i < specCount; i++) {
      OSData *spec = OSDynamicCast (OSData, specs->getObject (i));
      if ((spec != nullptr) && (spec->getLength () >= 4U)) {
        mPinSpis[i]   = AcPcieCore::readLe32 (reinterpret_cast<const uint8_t *> (spec->getBytesNoCopy ()));
        mHasPinSpi[i] = true;
      }
    }
  } else {
    OSData *rawIrqs = OSDynamicCast (OSData, provider->getProperty ("interrupts"));
    if (rawIrqs != nullptr) {
      const uint8_t *bytes     = reinterpret_cast<const uint8_t *> (rawIrqs->getBytesNoCopy ());
      uint32_t       specCount = rawIrqs->getLength () / 4U;
      if (specCount > AcPcieCore::kNumIntxPins) {
        specCount = AcPcieCore::kNumIntxPins;
      }
      for (uint32_t i = 0U; i < specCount; i++) {
        mPinSpis[i]   = AcPcieCore::readLe32 (bytes + (i * 4U));
        mHasPinSpi[i] = true;
      }
    }
  }

  // 3. Parse interrupt-map + interrupt-map-mask if present.
  uint32_t devMask  = 0x0000F800U;
  uint32_t pinMask  = 0x00000007U;
  OSData  *maskData = OSDynamicCast (OSData, provider->getProperty ("interrupt-map-mask"));
  if ((maskData != nullptr) && (maskData->getLength () >= 16U)) {
    const uint8_t *m = reinterpret_cast<const uint8_t *> (maskData->getBytesNoCopy ());
    devMask          = AcPcieCore::readLe32 (m + 0U);
    pinMask          = AcPcieCore::readLe32 (m + 12U);
  }
  mMatchDevInMap = (devMask != 0U);

  OSData *mapData = OSDynamicCast (OSData, provider->getProperty ("interrupt-map"));
  if (mapData != nullptr) {
    mInterruptMapCount = AcPcieCore::parseInterruptMap (reinterpret_cast<const uint8_t *> (mapData->getBytesNoCopy ()),
                                                        mapData->getLength (), devMask, pinMask, mInterruptMap,
                                                        AcPcieCore::kMaxInterruptMap);
  }
}

void
AcPcie::clearSmmuGbpaAbort (IOService *provider)
{
  uint64_t  smmuBase = 0ULL;
  OSObject *prop     = provider->getProperty ("smmu-base-phys");
  if (prop == nullptr) {
    return;
  }

  if (OSNumber *num = OSDynamicCast (OSNumber, prop)) {
    smmuBase = num->unsigned64BitValue ();
  } else if (OSData *data = OSDynamicCast (OSData, prop)) {
    if (data->getLength () >= 8U) {
      smmuBase = AcPcieCore::readLe64 (reinterpret_cast<const uint8_t *> (data->getBytesNoCopy ()));
    } else if (data->getLength () >= 4U) {
      smmuBase = AcPcieCore::readLe32 (reinterpret_cast<const uint8_t *> (data->getBytesNoCopy ()));
    }
  }

  if (smmuBase == 0ULL) {
    return;
  }

  constexpr uint64_t kPageMask     = 0x3FFFULL;
  constexpr uint32_t kSmmuCr0Off   = 0x20U;
  constexpr uint32_t kSmmuGbpaOff  = 0x44U;
  constexpr uint32_t kGbpaAbortBit = (1U << 20);
  constexpr uint32_t kGbpaUpdate   = (1U << 31);

  uint64_t alignedPa = smmuBase & ~kPageMask;
  uint64_t pageOff   = smmuBase & kPageMask;
  uint64_t mapSize   = ((pageOff + 0x1000ULL) > 0x4000ULL) ? 0x8000ULL : 0x4000ULL;

  IOMemoryDescriptor *desc =
    IOMemoryDescriptor::withPhysicalAddress ((IOPhysicalAddress)alignedPa, (IOByteCount)mapSize, kIODirectionInOut);
  if (desc == nullptr) {
    return;
  }

  IOMemoryMap *map = desc->map (kIOMapInhibitCache);
  if (map == nullptr) {
    desc->release ();
    return;
  }

  volatile uint8_t  *base    = reinterpret_cast<volatile uint8_t *> (map->getVirtualAddress ()) + pageOff;
  volatile uint32_t *cr0Reg  = reinterpret_cast<volatile uint32_t *> (base + kSmmuCr0Off);
  volatile uint32_t *gbpaReg = reinterpret_cast<volatile uint32_t *> (base + kSmmuGbpaOff);

  uint32_t cr0  = *cr0Reg;
  uint32_t gbpa = *gbpaReg;
  if (((cr0 & 1U) == 0U) && ((gbpa & kGbpaAbortBit) != 0U)) {
    for (uint32_t i = 0U; (i < 1000U) && ((*gbpaReg & kGbpaUpdate) != 0U); i++) {
      IODelay (10U);
    }
    uint32_t next = (gbpa & ~kGbpaAbortBit) | kGbpaUpdate;
    *gbpaReg      = next;
    __asm__ volatile ("dsb sy" ::: "memory");
    for (uint32_t i = 0U; (i < 1000U) && ((*gbpaReg & kGbpaUpdate) != 0U); i++) {
      IODelay (10U);
    }
    uint32_t after = *gbpaReg;
    IOLog ("AcPcie: SMMUv3 GBPA bypass at 0x%llx (0x%08x -> 0x%08x)\n", (unsigned long long)smmuBase, gbpa, after);
  }

  map->release ();
  desc->release ();
}

bool
AcPcie::configure (IOService *provider)
{
  mBuiltIn = (provider->getProperty ("external") == nullptr);
  clearSmmuGbpaAbort (provider);

  if (!super::configure (provider)) {
    IOLog ("AcPcie: IOPCIHostBridge::configure failed\n");
    return false;
  }

  mEcamMap = provider->mapDeviceMemoryWithIndex (0U);
  if (mEcamMap == nullptr) {
    IOLog ("AcPcie: failed to map ECAM MMIO (reg[0])\n");
    return false;
  }

  mEcamBase = reinterpret_cast<volatile uint8_t *> (mEcamMap->getVirtualAddress ());
  mEcamPhys = mEcamMap->getPhysicalAddress ();
  mEcamSize = mEcamMap->getLength ();
  if ((mEcamBase == nullptr) || (mEcamSize < 0x1000U)) {
    IOLog ("AcPcie: invalid ECAM mapping phys=0x%llx size=0x%llx\n", (unsigned long long)mEcamPhys,
           (unsigned long long)mEcamSize);
    return false;
  }

  uint8_t reqFirst = 0U;
  uint8_t reqLast  = 0xFFU;
  OSData *busRange = OSDynamicCast (OSData, provider->getProperty ("bus-range"));
  if ((busRange != nullptr) && (busRange->getLength () >= 8U)) {
    const uint8_t *b = reinterpret_cast<const uint8_t *> (busRange->getBytesNoCopy ());
    reqFirst         = (uint8_t)(AcPcieCore::readLe32 (b + 0U) & 0xFFU);
    reqLast          = (uint8_t)(AcPcieCore::readLe32 (b + 4U) & 0xFFU);
  }

  mFirstBus = reqFirst;
  mLastBus  = AcPcieCore::clampLastBus (reqFirst, reqLast, mEcamSize);

  configureRanges (provider);
  configureInterrupts (provider);

  IOLog ("AcPcie: configure ecam=0x%llx size=0x%llx bus=%u..%u ranges=%u irqMap=%u pin0=%u(%u) ctrl=%s\n",
         (unsigned long long)mEcamPhys, (unsigned long long)mEcamSize, (unsigned)mFirstBus, (unsigned)mLastBus,
         mRangeCount, mInterruptMapCount, mHasPinSpi[0] ? mPinSpis[0] : 0U, mHasPinSpi[0] ? 1U : 0U,
         (mInterruptControllerName != nullptr) ? mInterruptControllerName->getCStringNoCopy () : "(none)");

  return true;
}

bool
AcPcie::start (IOService *provider)
{
  if (mBuiltIn && (mDevicePublishNotifier == nullptr)) {
    OSDictionary *matching = IOService::serviceMatching ("IOPCIDevice");
    if (matching != nullptr) {
      mDevicePublishNotifier = IOService::addMatchingNotification (gIOPublishNotification, matching,
                                                                   &AcPcie::onPciDevicePublished, this, nullptr, 0);
      matching->release ();
    }
  }

  if (!super::start (provider)) {
    IOLog ("AcPcie: IOPCIHostBridge::start failed\n");
    return false;
  }

  markSubtreeBuiltIn ();

  IOLog ("AcPcie: started ecam=0x%llx bus=%u..%u\n", (unsigned long long)mEcamPhys, (unsigned)mFirstBus,
         (unsigned)mLastBus);
  return true;
}

void
AcPcie::stop (IOService *provider)
{
  if (mDevicePublishNotifier != nullptr) {
    mDevicePublishNotifier->remove ();
    mDevicePublishNotifier = nullptr;
  }

  super::stop (provider);
}

IODeviceMemory *
AcPcie::ioDeviceMemory (void)
{
  return nullptr;
}

UInt8
AcPcie::firstBusNum (void)
{
  return mFirstBus;
}

UInt8
AcPcie::lastBusNum (void)
{
  return mLastBus;
}

IOPCIAddressSpace
AcPcie::getBridgeSpace (void)
{
  IOPCIAddressSpace space;
  space.bits = ((uint32_t)mFirstBus) << 16;
  return space;
}

UInt32
AcPcie::configRead32 (IOPCIAddressSpace space, UInt8 offset)
{
  uint64_t off = 0ULL;
  if ((mEcamBase == nullptr) || ((offset & 3U) != 0U) ||
      !AcPcieCore::computeEcamOffset (space.bits, offset, mFirstBus, mLastBus, mEcamSize, 4U, &off)) {
    return 0xFFFFFFFFU;
  }

  return *reinterpret_cast<volatile const uint32_t *> (mEcamBase + off);
}

void
AcPcie::configWrite32 (IOPCIAddressSpace space, UInt8 offset, UInt32 data)
{
  uint64_t off = 0ULL;
  if ((mEcamBase == nullptr) || ((offset & 3U) != 0U) ||
      !AcPcieCore::computeEcamOffset (space.bits, offset, mFirstBus, mLastBus, mEcamSize, 4U, &off)) {
    return;
  }

  *reinterpret_cast<volatile uint32_t *> (mEcamBase + off) = data;
  __asm__ volatile ("dsb sy" ::: "memory");
}

UInt16
AcPcie::configRead16 (IOPCIAddressSpace space, UInt8 offset)
{
  uint64_t off = 0ULL;
  if ((mEcamBase == nullptr) || ((offset & 1U) != 0U) ||
      !AcPcieCore::computeEcamOffset (space.bits, offset, mFirstBus, mLastBus, mEcamSize, 2U, &off)) {
    return 0xFFFFU;
  }

  return *reinterpret_cast<volatile const uint16_t *> (mEcamBase + off);
}

void
AcPcie::configWrite16 (IOPCIAddressSpace space, UInt8 offset, UInt16 data)
{
  uint64_t off = 0ULL;
  if ((mEcamBase == nullptr) || ((offset & 1U) != 0U) ||
      !AcPcieCore::computeEcamOffset (space.bits, offset, mFirstBus, mLastBus, mEcamSize, 2U, &off)) {
    return;
  }

  *reinterpret_cast<volatile uint16_t *> (mEcamBase + off) = data;
  __asm__ volatile ("dsb sy" ::: "memory");
}

UInt8
AcPcie::configRead8 (IOPCIAddressSpace space, UInt8 offset)
{
  uint64_t off = 0ULL;
  if ((mEcamBase == nullptr) ||
      !AcPcieCore::computeEcamOffset (space.bits, offset, mFirstBus, mLastBus, mEcamSize, 1U, &off)) {
    return 0xFFU;
  }

  return *(mEcamBase + off);
}

void
AcPcie::configWrite8 (IOPCIAddressSpace space, UInt8 offset, UInt8 data)
{
  uint64_t off = 0ULL;
  if ((mEcamBase == nullptr) ||
      !AcPcieCore::computeEcamOffset (space.bits, offset, mFirstBus, mLastBus, mEcamSize, 1U, &off)) {
    return;
  }

  *(mEcamBase + off) = data;
  __asm__ volatile ("dsb sy" ::: "memory");
}

bool
AcPcie::attachInterruptsToNub (IOService *nub, const uint32_t *vectors, uint32_t count)
{
  if ((nub == nullptr) || (vectors == nullptr) || (count == 0U) || (mInterruptControllerName == nullptr)) {
    return false;
  }

  OSArray *specArr = OSArray::withCapacity (count);
  OSArray *ctrlArr = OSArray::withCapacity (count);
  if ((specArr == nullptr) || (ctrlArr == nullptr)) {
    OSSafeReleaseNULL (specArr);
    OSSafeReleaseNULL (ctrlArr);
    return false;
  }

  for (uint32_t i = 0U; i < count; i++) {
    uint32_t vec  = vectors[i];
    OSData  *data = OSData::withBytes (&vec, sizeof (vec));
    if (data == nullptr) {
      specArr->release ();
      ctrlArr->release ();
      return false;
    }
    specArr->setObject (data);
    data->release ();
    ctrlArr->setObject (mInterruptControllerName);
  }

  nub->setProperty (gIOInterruptSpecifiersKey, specArr);
  nub->setProperty (gIOInterruptControllersKey, ctrlArr);
  specArr->release ();
  ctrlArr->release ();
  return true;
}

void
AcPcie::markNubBuiltIn (IOService *nub) const
{
  if (!mBuiltIn || (nub == nullptr)) {
    return;
  }

  if ((nub->getProperty ("built-in") != nullptr) || (nub->getProperty ("IOPCITunnelled") != nullptr)) {
    return;
  }

  uint8_t zero = 0U;
  OSData *data = OSData::withBytes (&zero, sizeof (zero));
  if (data != nullptr) {
    nub->setProperty ("built-in", data);
    data->release ();
  }
}

bool
AcPcie::isDescendantOfSelf (IORegistryEntry *entry) const
{
  if (entry == nullptr) {
    return false;
  }

  IORegistryEntry *cur = entry;
  cur->retain ();
  bool found = false;
  for (uint32_t depth = 0U; (depth < 8U) && (cur != nullptr); depth++) {
    IORegistryEntry *parent = cur->copyParentEntry (gIOServicePlane);
    cur->release ();
    cur = parent;
    if (cur == this) {
      found = true;
      break;
    }
  }
  if (cur != nullptr) {
    cur->release ();
  }

  return found;
}

void
AcPcie::markSubtreeBuiltIn (void)
{
  if (!mBuiltIn) {
    return;
  }

  IORegistryIterator *iter = IORegistryIterator::iterateOver (this, gIOServicePlane, kIORegistryIterateRecursively);
  if (iter == nullptr) {
    return;
  }

  IORegistryEntry *entry = nullptr;
  while ((entry = iter->getNextObject ()) != nullptr) {
    if (IOPCIDevice *dev = OSDynamicCast (IOPCIDevice, entry)) {
      markNubBuiltIn (dev);
    }
  }

  iter->release ();
}

bool
AcPcie::onPciDevicePublished (void *target, void *refCon, IOService *newService, IONotifier *notifier)
{
  (void)refCon;
  (void)notifier;
  AcPcie *self = reinterpret_cast<AcPcie *> (target);
  if ((self == nullptr) || (newService == nullptr)) {
    return true;
  }

  if (self->isDescendantOfSelf (newService)) {
    self->markNubBuiltIn (newService);
  }

  return true;
}

bool
AcPcie::publishNub (IOPCIDevice *nub, UInt32 index)
{
  markNubBuiltIn (nub);

  if ((nub != nullptr) && (nub->IOService::getProperty (gIOInterruptSpecifiersKey) == nullptr)) {
    uint8_t pin = nub->configRead8 (kIOPCIConfigInterruptPin);
    if ((pin >= 1U) && (pin <= 4U)) {
      uint32_t spi = 0U;
      if (AcPcieCore::resolveLegacyIrq (nub->space.s.deviceNum, (uint32_t)(pin - 1U), mMatchDevInMap, mInterruptMap,
                                        mInterruptMapCount, mPinSpis, mHasPinSpi, &spi)) {
        attachInterruptsToNub (nub, &spi, 1U);
      }
    }
  }

  return super::publishNub (nub, index);
}

IOReturn
AcPcie::callPlatformFunction (const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2,
                              void *param3, void *param4)
{
  if (functionName != nullptr) {
    if ((functionName == mResolvePciIrqSym) || functionName->isEqualTo ("ResolvePCIInterrupt")) {
      uint32_t  devNum = (uint32_t)(uintptr_t)param2;
      uint32_t  pin0   = (uint32_t)(uintptr_t)param3;
      uint32_t *outIrq = reinterpret_cast<uint32_t *> (param4);
      if (outIrq == nullptr) {
        return kIOReturnBadArgument;
      }

      uint32_t spi = 0U;
      if (AcPcieCore::resolveLegacyIrq (devNum, pin0, mMatchDevInMap, mInterruptMap, mInterruptMapCount, mPinSpis,
                                        mHasPinSpi, &spi)) {
        markSubtreeBuiltIn ();
        *outIrq = spi;
        IOLog ("AcPcie: ResolvePCIInterrupt dev=%u pin=%u -> spi=%u\n", devNum, pin0, spi);
        return kIOReturnSuccess;
      }

      return kIOReturnUnsupported;
    }

    if ((functionName == mSetDeviceIrqsSym) || functionName->isEqualTo ("SetDeviceInterrupts")) {
      IOService      *nub     = reinterpret_cast<IOService *> (param1);
      const uint32_t *vectors = reinterpret_cast<const uint32_t *> (param2);
      uint32_t        count   = (uint32_t)(uintptr_t)param3;
      markNubBuiltIn (nub);
      if (attachInterruptsToNub (nub, vectors, count)) {
        return kIOReturnSuccess;
      }

      return kIOReturnError;
    }
  }

  return super::callPlatformFunction (functionName, waitForFunction, param1, param2, param3, param4);
}

IOReturn
AcPcie::setLinkSpeed (tIOPCILinkSpeed linkSpeed, bool retrain)
{
  (void)linkSpeed;
  (void)retrain;
  return kIOReturnUnsupported;
}

IOReturn
AcPcie::getLinkSpeed (tIOPCILinkSpeed *linkSpeed)
{
  (void)linkSpeed;
  return kIOReturnUnsupported;
}
