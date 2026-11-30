/*
 * Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * Based on Linux drivers/spmi/spmi-pmic-arb.c:
 *   Copyright (c) 2012-2015, 2017, 2021, The Linux Foundation. All rights reserved.
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>

// Qualcomm SPMI PMIC Arbiter register definitions (Linux drivers/spmi/spmi-pmic-arb.c)
static constexpr uint32_t kPmicArbVersion  = 0x0000u;
static constexpr uint32_t kPmicArbFeatures = 0x0004u;
static constexpr uint32_t kPmicArbVerV5Min = 0x50000000u;
static constexpr uint32_t kPmicArbVerV7Min = 0x70000000u;
static constexpr uint32_t kPmicArbVerV8Min = 0x80000000u;

static constexpr uint32_t kPmicArbCmd    = 0x00u;
static constexpr uint32_t kPmicArbStatus = 0x08u;
static constexpr uint32_t kPmicArbWdata0 = 0x10u;
static constexpr uint32_t kPmicArbWdata1 = 0x14u;
static constexpr uint32_t kPmicArbRdata0 = 0x18u;
static constexpr uint32_t kPmicArbRdata1 = 0x1Cu;

static constexpr uint32_t kPmicArbOpExtWriteL = 0u;
static constexpr uint32_t kPmicArbOpExtReadL  = 1u;

static constexpr uint32_t kPmicArbStsDone    = (1u << 0);
static constexpr uint32_t kPmicArbStsFail    = (1u << 1);
static constexpr uint32_t kPmicArbStsDenied  = (1u << 2);
static constexpr uint32_t kPmicArbStsDropped = (1u << 3);

static constexpr uint32_t kPmicArbMaxPeriphsV5 = 512u;
static constexpr uint32_t kPmicArbMaxPeriphsV7 = 1024u;
static constexpr uint32_t kPmicArbMaxPpid      = 4096u;
static constexpr uint16_t kPmicArbApidValid    = 0x8000u;
static constexpr uint32_t kPmicArbMaxChunk     = 8u;
static constexpr uint32_t kWrCacheSlots        = 16u;

struct AcSpmiXfer {
  uint8_t  sid;
  uint8_t  reserved;
  uint16_t addr;
  uint8_t *buf;
  uint32_t len;
};

struct AcSpmiApidEntry {
  uint16_t ppid;
  uint8_t  writeEe;
  uint8_t  reserved;
};

struct AcSpmiWrMapSlot {
  uint64_t            alignedPa;
  IOMemoryDescriptor *desc;
  IOMemoryMap        *map;
  volatile uint8_t   *base;
};

static bool
ReadPropU32 (IOService *provider, const char *name, uint32_t &outVal)
{
  OSObject *obj = provider->getProperty (name);
  if (obj == nullptr) {
    return false;
  }
  if (OSData *data = OSDynamicCast (OSData, obj)) {
    if (data->getLength () >= 4u) {
      outVal = *(const uint32_t *)data->getBytesNoCopy ();
      return true;
    }
  } else if (OSNumber *num = OSDynamicCast (OSNumber, obj)) {
    outVal = num->unsigned32BitValue ();
    return true;
  }
  return false;
}

static bool
ReadPropU64 (IOService *provider, const char *name, uint64_t &outVal)
{
  OSObject *obj = provider->getProperty (name);
  if (obj == nullptr) {
    return false;
  }
  if (OSData *data = OSDynamicCast (OSData, obj)) {
    if (data->getLength () >= 8u) {
      outVal = *(const uint64_t *)data->getBytesNoCopy ();
      return true;
    }
    if (data->getLength () >= 4u) {
      outVal = (uint64_t)(*(const uint32_t *)data->getBytesNoCopy ());
      return true;
    }
  } else if (OSNumber *num = OSDynamicCast (OSNumber, obj)) {
    outVal = num->unsigned64BitValue ();
    return true;
  }
  return false;
}

class AcQcomSpmi : public IOService {
OSDeclareDefaultStructors (AcQcomSpmi)

  public : virtual bool start (IOService *provider) override;
  virtual void     stop (IOService *provider) override;
  virtual void     free () override;
  virtual IOReturn callPlatformFunction (const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2,
                                         void *param3, void *param4) override;

private:
  IOMemoryMap      *mCoreMap  = nullptr;
  volatile uint8_t *mCoreBase = nullptr;
  uint64_t          mCoreSize = 0;

  IOMemoryDescriptor *mObsDesc    = nullptr;
  IOMemoryMap        *mObsMap     = nullptr;
  volatile uint8_t   *mObsBase    = nullptr;
  uint32_t            mObsPageOff = 0;

  IOMemoryDescriptor *mCnfgDesc    = nullptr;
  IOMemoryMap        *mCnfgMap     = nullptr;
  volatile uint8_t   *mCnfgBase    = nullptr;
  uint32_t            mCnfgPageOff = 0;

  uint64_t mChnlsPa   = 0;
  uint32_t mHwVer     = 0;
  uint32_t mEe        = 0;
  uint32_t mApidCount = 0;
  bool     mIsV7      = false;

  uint16_t        *mPpidToApid             = nullptr;
  AcSpmiApidEntry *mApidData               = nullptr;
  AcSpmiWrMapSlot  mWrCache[kWrCacheSlots] = {};
  uint32_t         mWrCacheNext            = 0;

  IOLock         *mLock     = nullptr;
  const OSSymbol *mReadSym  = nullptr;
  const OSSymbol *mWriteSym = nullptr;
  const OSSymbol *mInfoSym  = nullptr;

  static uint32_t rd32 (volatile uint8_t *base, uint32_t off)
  {
    uint32_t v = *(volatile uint32_t *)(base + off);
    __asm__ volatile ("dsb ld" ::: "memory");
    return v;
  }

  static void wr32 (volatile uint8_t *base, uint32_t off, uint32_t val)
  {
    *(volatile uint32_t *)(base + off) = val;
    __asm__ volatile ("dsb sy" ::: "memory");
  }

  static uint32_t fmtCmd (uint32_t opc, uint16_t addr, uint32_t bc)
  {
    return (opc << 27) | (((uint32_t)addr & 0xFFu) << 4) | (bc & 0x7u);
  }

  uint32_t apidMapOffset (uint32_t apid) const
  {
    return mIsV7 ? (0x2000u + 4u * apid) : (0x0900u + 4u * apid);
  }

  uint32_t apidOwnerOffset (uint32_t apid) const
  {
    return mIsV7 ? (4u * apid) : (0x0700u + 4u * apid);
  }

  uint32_t obsApidOffset (uint32_t apid) const
  {
    return mIsV7 ? (0x20u * apid) : (0x80u * apid);
  }

  uint64_t rwApidOffset (uint32_t apid) const
  {
    return mIsV7 ? ((uint64_t)0x1000u * apid) : ((uint64_t)0x10000u * apid);
  }

  bool              mapPhysWindow (uint64_t pa, uint64_t size, IOMemoryDescriptor **outDesc, IOMemoryMap **outMap,
                                   volatile uint8_t **outBase, uint32_t *outPageOff);
  volatile uint8_t *mapWriteChannelLocked (uint32_t apid);
  IOReturn          waitForDone (volatile uint8_t *chBase, uint8_t sid, uint16_t addr);
  IOReturn          readChunkLocked (uint8_t sid, uint16_t addr, uint8_t *buf, uint32_t len);
  IOReturn          writeChunkLocked (uint8_t sid, uint16_t addr, const uint8_t *buf, uint32_t len);
  IOReturn          spmiRead (const AcSpmiXfer *req);
  IOReturn          spmiWrite (const AcSpmiXfer *req);
  IOReturn          getApidInfo (uint32_t ppid, uint32_t *outApid, uint32_t *outWriteEe);
};

OSDefineMetaClassAndStructors (AcQcomSpmi, IOService)

  bool AcQcomSpmi::mapPhysWindow (uint64_t pa, uint64_t size, IOMemoryDescriptor **outDesc, IOMemoryMap **outMap,
                                  volatile uint8_t **outBase, uint32_t *outPageOff)
{
  uint64_t alignedPa = pa & ~0x3FFFULL;
  uint32_t pageOff   = (uint32_t)(pa - alignedPa);
  uint64_t alignedSz = ((uint64_t)pageOff + size + 0x3FFFULL) & ~0x3FFFULL;

  IOMemoryDescriptor *desc =
    IOMemoryDescriptor::withPhysicalAddress ((IOPhysicalAddress)alignedPa, (IOByteCount)alignedSz, kIODirectionInOut);
  if (desc == nullptr) {
    return false;
  }

  IOMemoryMap *map = desc->map (kIOMapInhibitCache);
  if (map == nullptr) {
    desc->release ();
    return false;
  }

  *outDesc    = desc;
  *outMap     = map;
  *outBase    = (volatile uint8_t *)map->getVirtualAddress () + pageOff;
  *outPageOff = pageOff;
  return true;
}

volatile uint8_t *
AcQcomSpmi::mapWriteChannelLocked (uint32_t apid)
{
  uint64_t chPa      = mChnlsPa + rwApidOffset (apid);
  uint64_t alignedPa = chPa & ~0x3FFFULL;
  uint32_t pageOff   = (uint32_t)(chPa - alignedPa);

  for (uint32_t i = 0; i < kWrCacheSlots; i++) {
    if ((mWrCache[i].map != nullptr) && (mWrCache[i].alignedPa == alignedPa)) {
      return mWrCache[i].base + pageOff;
    }
  }

  uint32_t slot = mWrCacheNext;
  mWrCacheNext  = (mWrCacheNext + 1u) % kWrCacheSlots;

  if (mWrCache[slot].map != nullptr) {
    mWrCache[slot].map->release ();
    mWrCache[slot].map = nullptr;
  }
  if (mWrCache[slot].desc != nullptr) {
    mWrCache[slot].desc->release ();
    mWrCache[slot].desc = nullptr;
  }
  mWrCache[slot].alignedPa = 0;
  mWrCache[slot].base      = nullptr;

  IOMemoryDescriptor *desc =
    IOMemoryDescriptor::withPhysicalAddress ((IOPhysicalAddress)alignedPa, 0x4000u, kIODirectionInOut);
  if (desc == nullptr) {
    return nullptr;
  }
  IOMemoryMap *map = desc->map (kIOMapInhibitCache);
  if (map == nullptr) {
    desc->release ();
    return nullptr;
  }

  mWrCache[slot].alignedPa = alignedPa;
  mWrCache[slot].desc      = desc;
  mWrCache[slot].map       = map;
  mWrCache[slot].base      = (volatile uint8_t *)map->getVirtualAddress ();
  return mWrCache[slot].base + pageOff;
}

IOReturn
AcQcomSpmi::waitForDone (volatile uint8_t *chBase, uint8_t sid, uint16_t addr)
{
  uint32_t status = 0;
  for (uint32_t i = 0; i < 1000u; i++) {
    status = rd32 (chBase, kPmicArbStatus);
    if ((status & kPmicArbStsDone) != 0u) {
      if ((status & kPmicArbStsFail) != 0u) {
        IOLog ("AcQcomSpmi: xfer failed sid=%u addr=0x%04x sts=0x%x\n", sid, addr, status);
        return kIOReturnIOError;
      }
      if ((status & kPmicArbStsDenied) != 0u) {
        IOLog ("AcQcomSpmi: xfer denied sid=%u addr=0x%04x sts=0x%x\n", sid, addr, status);
        return kIOReturnNotPrivileged;
      }
      if ((status & kPmicArbStsDropped) != 0u) {
        IOLog ("AcQcomSpmi: xfer dropped sid=%u addr=0x%04x sts=0x%x\n", sid, addr, status);
        return kIOReturnAborted;
      }
      return kIOReturnSuccess;
    }
    IODelay (1);
  }

  IOLog ("AcQcomSpmi: xfer timeout sid=%u addr=0x%04x sts=0x%x\n", sid, addr, status);
  return kIOReturnTimeout;
}

IOReturn
AcQcomSpmi::readChunkLocked (uint8_t sid, uint16_t addr, uint8_t *buf, uint32_t len)
{
  uint16_t ppid = (uint16_t)((((uint32_t)sid & 0xFu) << 8) | (((uint32_t)addr >> 8) & 0xFFu));
  uint16_t ent  = mPpidToApid[ppid];
  if ((ent & kPmicArbApidValid) == 0u) {
    return kIOReturnNotFound;
  }

  uint32_t          apid   = ent & ~kPmicArbApidValid;
  volatile uint8_t *chBase = mObsBase + obsApidOffset (apid);
  uint32_t          bc     = len - 1u;

  wr32 (chBase, kPmicArbCmd, fmtCmd (kPmicArbOpExtReadL, addr, bc));
  IOReturn kr = waitForDone (chBase, sid, addr);
  if (kr != kIOReturnSuccess) {
    return kr;
  }

  uint32_t d0 = rd32 (chBase, kPmicArbRdata0);
  uint32_t n0 = (len > 4u) ? 4u : len;
  for (uint32_t i = 0; i < n0; i++) {
    buf[i] = (uint8_t)((d0 >> (i * 8u)) & 0xFFu);
  }

  if (len > 4u) {
    uint32_t d1 = rd32 (chBase, kPmicArbRdata1);
    uint32_t n1 = len - 4u;
    for (uint32_t i = 0; i < n1; i++) {
      buf[4u + i] = (uint8_t)((d1 >> (i * 8u)) & 0xFFu);
    }
  }

  return kIOReturnSuccess;
}

IOReturn
AcQcomSpmi::writeChunkLocked (uint8_t sid, uint16_t addr, const uint8_t *buf, uint32_t len)
{
  uint16_t ppid = (uint16_t)((((uint32_t)sid & 0xFu) << 8) | (((uint32_t)addr >> 8) & 0xFFu));
  uint16_t ent  = mPpidToApid[ppid];
  if ((ent & kPmicArbApidValid) == 0u) {
    return kIOReturnNotFound;
  }

  uint32_t apid = ent & ~kPmicArbApidValid;
  if (mApidData[apid].writeEe != mEe) {
    IOLog ("AcQcomSpmi: write disallowed sid=%u addr=0x%04x apid=%u owner=%u ee=%u\n", sid, addr, apid,
           mApidData[apid].writeEe, mEe);
    return kIOReturnNotPrivileged;
  }

  volatile uint8_t *chBase = mapWriteChannelLocked (apid);
  if (chBase == nullptr) {
    return kIOReturnNoMemory;
  }

  uint32_t d0 = 0;
  uint32_t n0 = (len > 4u) ? 4u : len;
  for (uint32_t i = 0; i < n0; i++) {
    d0 |= ((uint32_t)buf[i]) << (i * 8u);
  }
  wr32 (chBase, kPmicArbWdata0, d0);

  if (len > 4u) {
    uint32_t d1 = 0;
    uint32_t n1 = len - 4u;
    for (uint32_t i = 0; i < n1; i++) {
      d1 |= ((uint32_t)buf[4u + i]) << (i * 8u);
    }
    wr32 (chBase, kPmicArbWdata1, d1);
  }

  uint32_t bc = len - 1u;
  wr32 (chBase, kPmicArbCmd, fmtCmd (kPmicArbOpExtWriteL, addr, bc));
  return waitForDone (chBase, sid, addr);
}

IOReturn
AcQcomSpmi::spmiRead (const AcSpmiXfer *req)
{
  if ((req == nullptr) || (req->buf == nullptr) || (req->len == 0u) || (req->sid > 15u)) {
    return kIOReturnBadArgument;
  }
  if ((mObsBase == nullptr) || (mPpidToApid == nullptr)) {
    return kIOReturnNotReady;
  }

  IOLockLock (mLock);
  uint32_t pos = 0;
  IOReturn kr  = kIOReturnSuccess;
  while (pos < req->len) {
    uint16_t curAddr    = (uint16_t)(req->addr + pos);
    uint32_t periphLeft = 0x100u - (curAddr & 0xFFu);
    uint32_t chunk      = req->len - pos;
    if (chunk > kPmicArbMaxChunk) {
      chunk = kPmicArbMaxChunk;
    }
    if (chunk > periphLeft) {
      chunk = periphLeft;
    }
    kr = readChunkLocked (req->sid, curAddr, req->buf + pos, chunk);
    if (kr != kIOReturnSuccess) {
      break;
    }
    pos += chunk;
  }
  IOLockUnlock (mLock);
  return kr;
}

IOReturn
AcQcomSpmi::spmiWrite (const AcSpmiXfer *req)
{
  if ((req == nullptr) || (req->buf == nullptr) || (req->len == 0u) || (req->sid > 15u)) {
    return kIOReturnBadArgument;
  }
  if ((mChnlsPa == 0ULL) || (mPpidToApid == nullptr) || (mApidData == nullptr)) {
    return kIOReturnNotReady;
  }

  IOLockLock (mLock);
  uint32_t pos = 0;
  IOReturn kr  = kIOReturnSuccess;
  while (pos < req->len) {
    uint16_t curAddr    = (uint16_t)(req->addr + pos);
    uint32_t periphLeft = 0x100u - (curAddr & 0xFFu);
    uint32_t chunk      = req->len - pos;
    if (chunk > kPmicArbMaxChunk) {
      chunk = kPmicArbMaxChunk;
    }
    if (chunk > periphLeft) {
      chunk = periphLeft;
    }
    kr = writeChunkLocked (req->sid, curAddr, req->buf + pos, chunk);
    if (kr != kIOReturnSuccess) {
      break;
    }
    pos += chunk;
  }
  IOLockUnlock (mLock);
  return kr;
}

IOReturn
AcQcomSpmi::getApidInfo (uint32_t ppid, uint32_t *outApid, uint32_t *outWriteEe)
{
  if ((ppid >= kPmicArbMaxPpid) || (mPpidToApid == nullptr) || (mApidData == nullptr)) {
    return kIOReturnBadArgument;
  }

  uint16_t ent = mPpidToApid[ppid];
  if ((ent & kPmicArbApidValid) == 0u) {
    return kIOReturnNotFound;
  }

  uint32_t apid = ent & ~kPmicArbApidValid;
  if (outApid != nullptr) {
    *outApid = apid;
  }
  if (outWriteEe != nullptr) {
    *outWriteEe = mApidData[apid].writeEe;
  }
  return kIOReturnSuccess;
}

bool
AcQcomSpmi::start (IOService *provider)
{
  if (!IOService::start (provider)) {
    return false;
  }

  mLock     = IOLockAlloc ();
  mReadSym  = OSSymbol::withCString ("AcSpmiRead");
  mWriteSym = OSSymbol::withCString ("AcSpmiWrite");
  mInfoSym  = OSSymbol::withCString ("AcSpmiGetApidInfo");
  if ((mLock == nullptr) || (mReadSym == nullptr) || (mWriteSym == nullptr) || (mInfoSym == nullptr)) {
    return false;
  }

  uint64_t obsPa  = 0;
  uint64_t cnfgPa = 0;
  if (!ReadPropU64 (provider, "spmi-chnls-pa", mChnlsPa) || !ReadPropU64 (provider, "spmi-obsrvr-pa", obsPa) ||
      !ReadPropU64 (provider, "spmi-cnfg-pa", cnfgPa)) {
    IOLog ("AcQcomSpmi: missing required spmi-*-pa properties\n");
    return false;
  }
  (void)ReadPropU32 (provider, "spmi-ee", mEe);
  if (mEe > 5u) {
    IOLog ("AcQcomSpmi: invalid spmi-ee=%u\n", mEe);
    return false;
  }

  mCoreMap = provider->mapDeviceMemoryWithIndex (0);
  if (mCoreMap == nullptr) {
    IOLog ("AcQcomSpmi: failed to map core MMIO\n");
    return false;
  }
  mCoreBase = (volatile uint8_t *)mCoreMap->getVirtualAddress ();
  mCoreSize = (uint64_t)mCoreMap->getLength ();

  mHwVer = rd32 (mCoreBase, kPmicArbVersion);
  if ((mHwVer < kPmicArbVerV5Min) || (mHwVer >= kPmicArbVerV8Min)) {
    IOLog ("AcQcomSpmi: unsupported PMIC arbiter version 0x%08x\n", mHwVer);
    return false;
  }
  mIsV7 = (mHwVer >= kPmicArbVerV7Min);

  uint32_t maxPeriphs = mIsV7 ? kPmicArbMaxPeriphsV7 : kPmicArbMaxPeriphsV5;
  mApidCount          = rd32 (mCoreBase, kPmicArbFeatures) & 0x7FFu;
  if ((mApidCount == 0u) || (mApidCount > maxPeriphs)) {
    mApidCount = maxPeriphs;
  }

  // Map observer window for our EE (v5: 0x10000*ee, size 0x10000; v7: 0x8000*ee, size 0x8000)
  uint64_t obsWinPa = obsPa + (mIsV7 ? (0x8000ULL * mEe) : (0x10000ULL * mEe));
  uint64_t obsWinSz = mIsV7 ? 0x8000ULL : 0x10000ULL;
  if (!mapPhysWindow (obsWinPa, obsWinSz, &mObsDesc, &mObsMap, &mObsBase, &mObsPageOff)) {
    IOLog ("AcQcomSpmi: failed to map observer window 0x%llx\n", (unsigned long long)obsWinPa);
    return false;
  }

  // Map cnfg ownership table (v5: cnfg+0x700..0xEFF; v7: cnfg+0x000..0xFFF)
  uint64_t cnfgSz = mIsV7 ? (4ULL * mApidCount) : (0x700ULL + 4ULL * mApidCount);
  if (!mapPhysWindow (cnfgPa, cnfgSz, &mCnfgDesc, &mCnfgMap, &mCnfgBase, &mCnfgPageOff)) {
    IOLog ("AcQcomSpmi: failed to map cnfg window 0x%llx\n", (unsigned long long)cnfgPa);
    return false;
  }

  mPpidToApid = (uint16_t *)IOMalloc (kPmicArbMaxPpid * sizeof (uint16_t));
  mApidData   = (AcSpmiApidEntry *)IOMalloc (maxPeriphs * sizeof (AcSpmiApidEntry));
  if ((mPpidToApid == nullptr) || (mApidData == nullptr)) {
    IOLog ("AcQcomSpmi: failed to allocate APID tables\n");
    return false;
  }
  bzero (mPpidToApid, kPmicArbMaxPpid * sizeof (uint16_t));
  bzero (mApidData, maxPeriphs * sizeof (AcSpmiApidEntry));

  uint32_t validApids = 0;
  uint32_t eeOwned    = 0;
  uint32_t mapLimit   = (mCoreSize > 0xFFFFFFFFULL) ? 0xFFFFFFFFu : (uint32_t)mCoreSize;
  for (uint32_t i = 0; i < mApidCount; i++) {
    uint32_t mapOff = apidMapOffset (i);
    if ((mapOff + 4u) > mapLimit) {
      break;
    }

    uint32_t regval = rd32 (mCoreBase, mapOff);
    if (regval == 0u) {
      continue;
    }

    uint16_t ppid    = (uint16_t)((regval >> 8) & 0xFFFu);
    uint32_t ownReg  = rd32 (mCnfgBase, apidOwnerOffset (i));
    uint8_t  writeEe = (uint8_t)(ownReg & 0x7u);

    mApidData[i].ppid    = ppid;
    mApidData[i].writeEe = writeEe;
    validApids++;
    if (writeEe == mEe) {
      eeOwned++;
    }

    bool alreadyValid = ((mPpidToApid[ppid] & kPmicArbApidValid) != 0u);
    if (!alreadyValid || (writeEe == mEe)) {
      mPpidToApid[ppid] = (uint16_t)(i | kPmicArbApidValid);
    }
  }

  IOLog ("AcQcomSpmi: PMIC arbiter %s (0x%08x) ee=%u apids=%u valid=%u eeOwned=%u\n", mIsV7 ? "v7" : "v5", mHwVer, mEe,
         mApidCount, validApids, eeOwned);

  registerService ();
  return true;
}

IOReturn
AcQcomSpmi::callPlatformFunction (const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2,
                                  void *param3, void *param4)
{
  if (functionName != nullptr) {
    if (functionName == mReadSym) {
      return spmiRead ((const AcSpmiXfer *)param1);
    }
    if (functionName == mWriteSym) {
      return spmiWrite ((const AcSpmiXfer *)param1);
    }
    if (functionName == mInfoSym) {
      return getApidInfo ((uint32_t)(uintptr_t)param1, (uint32_t *)param2, (uint32_t *)param3);
    }
  }

  return IOService::callPlatformFunction (functionName, waitForFunction, param1, param2, param3, param4);
}

void
AcQcomSpmi::stop (IOService *provider)
{
  IOService::stop (provider);
}

void
AcQcomSpmi::free ()
{
  for (uint32_t i = 0; i < kWrCacheSlots; i++) {
    if (mWrCache[i].map != nullptr) {
      mWrCache[i].map->release ();
      mWrCache[i].map = nullptr;
    }
    if (mWrCache[i].desc != nullptr) {
      mWrCache[i].desc->release ();
      mWrCache[i].desc = nullptr;
    }
  }

  if (mPpidToApid != nullptr) {
    IOFree (mPpidToApid, kPmicArbMaxPpid * sizeof (uint16_t));
    mPpidToApid = nullptr;
  }
  if (mApidData != nullptr) {
    uint32_t maxPeriphs = mIsV7 ? kPmicArbMaxPeriphsV7 : kPmicArbMaxPeriphsV5;
    IOFree (mApidData, maxPeriphs * sizeof (AcSpmiApidEntry));
    mApidData = nullptr;
  }

  if (mCnfgMap != nullptr) {
    mCnfgMap->release ();
    mCnfgMap = nullptr;
  }
  if (mCnfgDesc != nullptr) {
    mCnfgDesc->release ();
    mCnfgDesc = nullptr;
  }
  if (mObsMap != nullptr) {
    mObsMap->release ();
    mObsMap = nullptr;
  }
  if (mObsDesc != nullptr) {
    mObsDesc->release ();
    mObsDesc = nullptr;
  }
  if (mCoreMap != nullptr) {
    mCoreMap->release ();
    mCoreMap = nullptr;
  }

  if (mReadSym != nullptr) {
    mReadSym->release ();
    mReadSym = nullptr;
  }
  if (mWriteSym != nullptr) {
    mWriteSym->release ();
    mWriteSym = nullptr;
  }
  if (mInfoSym != nullptr) {
    mInfoSym->release ();
    mInfoSym = nullptr;
  }
  if (mLock != nullptr) {
    IOLockFree (mLock);
    mLock = nullptr;
  }

  IOService::free ();
}
