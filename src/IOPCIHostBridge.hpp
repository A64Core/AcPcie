/*
 * Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <IOKit/pci/IOPCIBridge.h>

class IOPCIHostBridgeData;

/*
 * Minimal ABI declaration of IOPCIFamily's IOPCIHostBridge root bridge base class
 * for arm64e kernels. On Apple Silicon, IOPCIBridge::configOp(kConfigOpAddHostBridge)
 * requires the host bridge instance to inherit from IOPCIHostBridge so probe()
 * allocates IOPCIHostBridgeData and configure() binds it to IOPCIBridge::reserved.
 */
class IOPCIHostBridge : public IOPCIBridge {
OSDeclareDefaultStructors (IOPCIHostBridge)

  public : virtual bool start (IOService *provider) override;
  virtual void       free (void) override;
  virtual IOService *probe (IOService *provider, SInt32 *score) override;
  virtual bool       configure (IOService *provider) override;

  bool allChildrenPoweredOn (void);

  IOPCIHostBridgeData *bridgeData;
  uint32_t             _domainId;

protected:
  virtual IOReturn setLinkSpeed (tIOPCILinkSpeed linkSpeed, bool retrain) override;
  virtual IOReturn getLinkSpeed (tIOPCILinkSpeed *linkSpeed) override;

private:
  bool        childPublished (void *refcon, IOService *newService, IONotifier *notifier);
  IONotifier *_publishNotifier;
};

static_assert (sizeof (IOPCIBridge) == 0xA0, "IOPCIBridge size mismatch");
static_assert (sizeof (IOPCIHostBridge) == 0xB8, "IOPCIHostBridge size mismatch");
