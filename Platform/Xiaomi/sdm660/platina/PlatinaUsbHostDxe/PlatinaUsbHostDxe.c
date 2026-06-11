/** @file
  PlatinaUsbHostDxe - USB Host controller init for platina (Xiaomi Mi 8 Lite, SDM660).

  This driver is based on the OFFICIAL Qualcomm UEFI source code for SDM660
  (sources-sdm660/BOOT.XF.1.4 / UsbConfigLib/UsbConfigUsbCores.c).

  Key design decisions:
  1. NO PHYSOFTRST - ABL (fastboot) fully initialises the QUSB2 PHY including
     PLL, tune registers, etc.  Issuing PHYSOFTRST resets the PHY internal
     registers and causes PLL unlock (PHY_PLL_STS goes to 0x00) - no UTMI
     clock -> XHCI freeze.  We leave ABL's PHY intact.

  2. GENERAL_CFG HS-only sequence is taken VERBATIM from Qualcomm source
     (SynopsysInitCommon in UsbConfigUsbCores.c):
       a. PIPE_UTMI_CLK_DIS  = 1   (0x100, BIT8)  disable PIPE clock path
       b. wait 10 us
       c. PIPE_UTMI_CLK_SEL  = 1   (0x001, BIT0)  select UTMI clock
       d. PIPE3_PHYSTATUS_SW = 1   (0x008, BIT3)  SW control of SS PHY status
       e. PIPE3_SET_PHYSTATUS_SW = 0 (0x200,BIT9) assert PHYSTATUS=0 (PHY ok)
       f. wait 10 us
       g. PIPE_UTMI_CLK_DIS  = 0              re-enable clock path

     BIT masks from HalusbHWIO.h:
       PIPE_UTMI_CLK_SEL_BMSK       = 0x001 (BIT0)
       PIPE3_PHYSTATUS_SW_BMSK      = 0x008 (BIT3)
       PIPE_UTMI_CLK_DIS_BMSK       = 0x100 (BIT8)
       PIPE3_SET_PHYSTATUS_SW_BMSK  = 0x200 (BIT9) <- MUST BE CLEARED

  3. DWC3 host config matches Qualcomm SynopsysInitHostConfig:
       GCTL.PRTCAPDIR = HOST, U2EXIT_LFPS = 1
       WCE enabled on both HS and SS ports

  Copyright (c) 2024, Fraykiee. All rights reserved.
  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <Uefi.h>
#include <Library/DebugLib.h>
#include <Library/IoLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiLib.h>
#include <Library/NonDiscoverableDeviceRegistrationLib.h>
#include <Protocol/UsbIo.h>
#include <Protocol/SimpleTextIn.h>
#include <Protocol/Usb2HostController.h>

// ---- USB30 / DWC3 register map ----------------------------------------------
#define USB30_PRIM_BASE      0x0A800000UL
#define USB30_MMIO_SIZE      0x00100000UL

// DWC3 global registers (offsets from USB30_PRIM_BASE, same as HWIO)
#define DWC3_GSBUSCFG0      (USB30_PRIM_BASE + 0xC100)
#define DWC3_GSBUSCFG1      (USB30_PRIM_BASE + 0xC104)
#define DWC3_GRXTHRCFG     (USB30_PRIM_BASE + 0xC10C)
#define DWC3_GCTL          (USB30_PRIM_BASE + 0xC110)
#define DWC3_GUSB2PHYCFG   (USB30_PRIM_BASE + 0xC200)
#define DWC3_GUSB3PIPECTL  (USB30_PRIM_BASE + 0xC2C0)

// GCTL bits
#define GCTL_PRTCAPDIR_MASK  (BIT12 | BIT13)
#define GCTL_PRTCAPDIR_HOST   BIT12
#define GCTL_U2EXIT_LFPS      BIT2

// GUSB2PHYCFG bits - note: do NOT set SUSPHY for HS PHY (kills UTMI clock)
#define GUSB2PHYCFG_SUSPHY   BIT6
#define GUSB2PHYCFG_ENBLSLPM BIT8   // Device mode only; don't set for host

// GUSB3PIPECTL - SUSPHY=BIT17 suspends SS PHY at DWC3 level
// NOTE: bit24 (SS PHY PHYSOFTRST) is LEFT AS ABL SET IT.  With
// PIPE_UTMI_CLK_SEL=1 in GENERAL_CFG, XHCI uses UTMI clock anyway.

// ---- XHCI port registers (relative to XHCI operational base) ---------------
// CapLen = 0x20 for SDM660, so ops base = USB30_PRIM_BASE + 0x20
#define XHCI_OPS_BASE        (USB30_PRIM_BASE + 0x20)
#define XHCI_PORTSC_SS       (XHCI_OPS_BASE + 0x400)  // Port 1 (SS)
#define XHCI_PORTSC_HS       (XHCI_OPS_BASE + 0x410)  // Port 2 (HS)
#define PORTSC_WCE           BIT20   // Wake on Connect Enable

// ---- QSCRATCH (HWIO_GENERAL_CFG from HalusbHWIO.h) -------------------------
#define USB30_QSCRATCH_BASE          (USB30_PRIM_BASE + 0x000F8800)
#define QSCRATCH_GENERAL_CFG         (USB30_QSCRATCH_BASE + 0x08)
#define QSCRATCH_HS_PHY_CTRL         (USB30_QSCRATCH_BASE + 0x10)

// GENERAL_CFG bitmasks (from HalusbHWIO.h - VERIFIED from Qualcomm source)
#define GENERAL_CFG_PIPE_UTMI_CLK_SEL       0x001U   // BIT0
#define GENERAL_CFG_PIPE3_PHYSTATUS_SW       0x008U   // BIT3
#define GENERAL_CFG_PIPE_UTMI_CLK_DIS        0x100U   // BIT8
#define GENERAL_CFG_PIPE3_SET_PHYSTATUS_SW   0x200U   // BIT9 (must CLEAR)

// QSCRATCH_HS_PHY_CTRL bits
#define SW_SESSVLD_SEL      BIT28
#define UTMI_OTG_VBUS_VALID BIT20

// ---- QUSB2 HS PHY (PERIPH_SS_QUSB2PHY_PRIM) ---------------------------------
// Base = PERIPH_SS_AHB2PHY_WEST_BASE(0x0C010000) + 0x2000.  Register offsets and
// the init value table below are taken VERBATIM from the official Qualcomm
// source for SDM660:
//   - UsbSharedLib/UsbSharedLib.c        (usb_shared_hs_phy_init)
//   - Settings/Qusb/qusb_phy_settings.c  (qusb_dci_hs_phy_cfg_address/value)
//   - QusbDciCommonLib/qusb_dci_common_hwio_Sdm660.h (register offsets)
#define QUSB2PHY_PRIM_BASE   0x0C012000UL
#define QUSB2PHY_PLL_TUNE         (QUSB2PHY_PRIM_BASE + 0x08)
#define QUSB2PHY_PLL_USER_CTL1    (QUSB2PHY_PRIM_BASE + 0x0C)
#define QUSB2PHY_PLL_USER_CTL2    (QUSB2PHY_PRIM_BASE + 0x10)
#define QUSB2PHY_PLL_PWR_CTL      (QUSB2PHY_PRIM_BASE + 0x18)
#define QUSB2PHY_PLL_AUTOPGM_CTL1 (QUSB2PHY_PRIM_BASE + 0x1C)
#define QUSB2PHY_PLL_STATUS  0x38   // offset from PHY base
#define QUSB2PHY_PLL_STATUS_REG   (QUSB2PHY_PRIM_BASE + QUSB2PHY_PLL_STATUS)
#define QUSB2PHY_PORT_TUNE1       (QUSB2PHY_PRIM_BASE + 0x80)
#define QUSB2PHY_PORT_TUNE2       (QUSB2PHY_PRIM_BASE + 0x84)
#define QUSB2PHY_PORT_TUNE3       (QUSB2PHY_PRIM_BASE + 0x88)
#define QUSB2PHY_PORT_TUNE4       (QUSB2PHY_PRIM_BASE + 0x8C)
#define QUSB2PHY_PORT_TUNE5       (QUSB2PHY_PRIM_BASE + 0x90)
#define QUSB2PHY_PORT_TEST2       (QUSB2PHY_PRIM_BASE + 0x9C)
#define QUSB2PHY_PORT_POWERDOWN   (QUSB2PHY_PRIM_BASE + 0xB4)
#define QUSB2PHY_POWERDOWN_BIT    0x01U
// PLL_STATUS: lock field is bits[7:5], lock indicator is bit5 ((reg>>5)&1).
#define QUSB2PHY_PLL_LOCK_BIT     0x20U

// AHB2PHY one-wait-state config (PERIPH_SS_AHB2PHY_SWMAN + 0x10), write 0x11
// to enable single-wait-state reads/writes before touching the PHY CSRs.
#define AHB2PHY_TOP_CFG      0x0C016010UL

// GCC QUSB2PHY_PRIM block-async-reset (CLK_CTL_BASE 0x00100000 + 0x12000)
#define GCC_QUSB2PHY_PRIM_BCR 0x00112000UL
#define GCC_BLK_ARES_BIT      0x01U

// GCC USB30 link + SS-PHY block resets and the USB30 power domain.
// (CLK_CTL_BASE 0x00100000 + offsets.)  ABL leaves the DWC3 core in device
// (fastboot peripheral) state; per the DWC3 databook a clean link/core reset
// is required before reconfiguring it as a host.  Verbatim from Qualcomm
// SynopsysGccReset / Usb30InitCommon.
#define GCC_USB_30_BCR        0x0010F000UL
#define GCC_USB_30_GDSCR      0x0010F004UL
#define GCC_USB3_PHY_BCR      0x00150020UL
#define GCC_USB3PHY_PHY_BCR   0x00150024UL
#define GCC_GDSC_SW_COLLAPSE  0x01U
#define GCC_GDSC_PWR_ON       0x80000000U

// HSTX_TRIM per-chip calibration fuse (QFPROM_CORR_CALIB_ROW11_LSB) and the
// TUNE2 field it feeds.  SECURITY_CONTROL_BASE(0x00780000) + 0x4240.
#define QFPROM_CALIB_ROW11_LSB    (0x00780000UL + 0x4240)
#define QFPROM_HSTX_TRIM_BMSK     0x1E000000U   // bits[28:25]
#define QFPROM_HSTX_TRIM_SHFT     25
#define QUSB2PHY_TUNE2_HSTX_BMSK  0xF0U         // TUNE2 bits[7:4]
#define QUSB2PHY_TUNE2_HSTX_SHFT  4
#define QUSB_HSTX_TRIM_OFFSET     2

// ---- SPMI (for PM660 OTG VBUS boost) ----------------------------------------
#define QCOM_SPMI_PROTOCOL_GUID \
  { 0xfa5f306b, 0xf47d, 0x4ac4, { 0xa4, 0x7d, 0x88, 0x2f, 0x82, 0x04, 0xec, 0x30 } }

typedef struct _QCOM_SPMI_PROTOCOL QCOM_SPMI_PROTOCOL;
#define SPMI_ACCESS_PRIORITY_LOW 0
typedef UINT32 (EFIAPI *SPMI_READLONG) (IN QCOM_SPMI_PROTOCOL*, IN UINT32, IN UINT32, IN UINT32, OUT UINT8*, IN UINT32, OUT UINT32*);
typedef UINT32 (EFIAPI *SPMI_WRITELONG)(IN QCOM_SPMI_PROTOCOL*, IN UINT32, IN UINT32, IN UINT32, IN UINT8*, IN UINT32);
struct _QCOM_SPMI_PROTOCOL { UINT64 R; SPMI_READLONG ReadLong; SPMI_WRITELONG WriteLong; VOID *A; VOID *B; };

STATIC EFI_GUID           mSpmiGuid = QCOM_SPMI_PROTOCOL_GUID;
STATIC QCOM_SPMI_PROTOCOL *mSpmi   = NULL;

// ---- Clock protocol ----------------------------------------------------------
#define EFI_CLOCK_PROTOCOL_GUID \
  { 0x241AFAE6, 0x885F, 0x4F6C, { 0xA7, 0xEA, 0xC2, 0x8E, 0xAB, 0x79, 0xC3, 0xE5 } }

typedef struct _EFI_CLOCK_PROTOCOL EFI_CLOCK_PROTOCOL;
typedef enum { AT_LEAST=0, AT_MOST, CLOSEST, EXACT } EFI_CLOCK_FREQUENCY_TYPE;
typedef EFI_STATUS (EFIAPI *CLK_GET_ID)  (IN EFI_CLOCK_PROTOCOL*, IN CONST CHAR8*, OUT UINTN*);
typedef EFI_STATUS (EFIAPI *CLK_ENABLE)  (IN EFI_CLOCK_PROTOCOL*, IN UINTN);
typedef EFI_STATUS (EFIAPI *CLK_SET_FREQ)(IN EFI_CLOCK_PROTOCOL*, IN UINTN, IN UINT32, IN EFI_CLOCK_FREQUENCY_TYPE, OUT UINT32*);
typedef EFI_STATUS (EFIAPI *PD_GET_ID)   (IN EFI_CLOCK_PROTOCOL*, IN CONST CHAR8*, OUT UINTN*);
typedef EFI_STATUS (EFIAPI *PD_ENABLE)   (IN EFI_CLOCK_PROTOCOL*, IN UINTN);
struct _EFI_CLOCK_PROTOCOL { UINT64 V; CLK_GET_ID GetClockID; CLK_ENABLE EnableClock; VOID *Dis;
  VOID *A; VOID *B; CLK_SET_FREQ SetClockFreqHz; VOID *C; VOID *D;
  VOID *SelExt; PD_GET_ID GetClockPowerDomainID; PD_ENABLE EnableClockPowerDomain; };

STATIC EFI_GUID            mClockGuid = EFI_CLOCK_PROTOCOL_GUID;
STATIC EFI_CLOCK_PROTOCOL *mClock    = NULL;

// ---- SPMI helpers -----------------------------------------------------------
STATIC BOOLEAN SpmiReadByte  (UINT32 Sl, UINT32 A, UINT8 *V) {
  UINT32 N=0, R; *V=0;
  if (!mSpmi) return FALSE;
  R = mSpmi->ReadLong (mSpmi, Sl, SPMI_ACCESS_PRIORITY_LOW, A, V, 1, &N);
  return (BOOLEAN)(R==0 && N!=0);
}
STATIC BOOLEAN SpmiWriteByte (UINT32 Sl, UINT32 A, UINT8 V) {
  if (!mSpmi) return FALSE;
  return (BOOLEAN)(mSpmi->WriteLong (mSpmi, Sl, SPMI_ACCESS_PRIORITY_LOW, A, &V, 1)==0);
}
STATIC VOID SpmiRMW (UINT32 Sl, UINT32 A, UINT8 Mask, UINT8 Val) {
  UINT8 T=0; SpmiReadByte (Sl,A,&T); SpmiWriteByte (Sl,A,(T&~Mask)|(Val&Mask));
}

// ---- Clock helpers ----------------------------------------------------------
typedef struct { CONST CHAR8 *Name; UINT32 Freq; } USB_CLK;
STATIC USB_CLK mClks[] = {
  { "gcc_cfg_noc_usb3_axi_clk",    120000000 },
  { "gcc_aggre2_usb3_axi_clk",     120000000 },
  { "gcc_usb30_master_clk",        120000000 },
  { "gcc_usb30_sleep_clk",                 0 },
  { "gcc_usb30_mock_utmi_clk",      19200000 },
  { "gcc_usb_phy_cfg_ahb2phy_clk",         0 },
  { "gcc_usb3_phy_aux_clk",          1200000 },
};

// ---- USB30 link reset (verbatim from Qualcomm SynopsysGccReset) --------------
// Hard-resets the DWC3 core and the HS/SS PHY blocks via GCC, after a GDSC
// power-collapse cycle.  Without this the DWC3 core keeps the device-mode state
// ABL left behind, so a host-mode switch enumerates only partially and control
// transfers fail with USB transaction errors.  Clocks stay enabled across the
// block reset (BCR resets logic, not the clock branches).
STATIC VOID
ResetUsb30Link (VOID)
{
  UINT32 Cnt;

  // Power-collapse cycle the USB30 GDSC to clear any ambiguous initial state.
  MmioOr32  (GCC_USB_30_GDSCR, GCC_GDSC_SW_COLLAPSE);
  gBS->Stall (100);
  MmioAnd32 (GCC_USB_30_GDSCR, ~GCC_GDSC_SW_COLLAPSE);
  for (Cnt = 0; Cnt < 100; Cnt++) {
    if (MmioRead32 (GCC_USB_30_GDSCR) & GCC_GDSC_PWR_ON) break;
    gBS->Stall (10);
  }

  // Assert block-async-reset on the DWC3 link + HS PHY + SS PHY blocks.
  MmioOr32 (GCC_USB_30_BCR,        GCC_BLK_ARES_BIT);
  MmioOr32 (GCC_QUSB2PHY_PRIM_BCR, GCC_BLK_ARES_BIT);
  MmioOr32 (GCC_USB3_PHY_BCR,      GCC_BLK_ARES_BIT);
  MmioOr32 (GCC_USB3PHY_PHY_BCR,   GCC_BLK_ARES_BIT);
  gBS->Stall (100);
  // Deassert in reverse order.
  MmioAnd32 (GCC_USB3PHY_PHY_BCR,   ~GCC_BLK_ARES_BIT);
  MmioAnd32 (GCC_USB3_PHY_BCR,      ~GCC_BLK_ARES_BIT);
  MmioAnd32 (GCC_QUSB2PHY_PRIM_BCR, ~GCC_BLK_ARES_BIT);
  MmioAnd32 (GCC_USB_30_BCR,        ~GCC_BLK_ARES_BIT);
  gBS->Stall (100);

  DEBUG ((EFI_D_INFO, "PlatinaUsbHostDxe: USB30 link reset, GDSCR=0x%08x\n",
          MmioRead32 (GCC_USB_30_GDSCR)));
}

// ---- QUSB2 HS PHY init (verbatim from Qualcomm usb_shared_hs_phy_init) -------
// ABL leaves the QUSB2 PHY configured for DEVICE (peripheral) mode after a
// fastboot session.  In that state the analog front-end tune registers and the
// PLL are programmed for the device-side use case; downstream connect/squelch
// detection for HOST mode is not set up, so a plugged-in keyboard/mouse gets
// VBUS but never enumerates (PORTSC CCS stays 0).
//
// This reproduces the vendor flow:
//   1. one-wait-state AHB2PHY config (so PHY CSR writes land)
//   2. GCC block-async-reset of the QUSB2 PHY (NOT the DWC3 GUSB2PHYCFG
//      PHYSOFTRST - that one resets the PLL without reprogramming it)
//   3. POWERDOWN, program the 11-register tune/PLL table, POWERUP
//   4. wait the recommended PLL lock delay and poll PLL_STATUS for lock
STATIC EFI_STATUS
InitHsUsbPhy (VOID)
{
  STATIC CONST struct { UINTN Addr; UINT8 Val; } PhyCfg[] = {
    { QUSB2PHY_PORT_TUNE1,       0xF8 },   // idx0: vendor default (SQ0_TRIM=7 max);
                                           // lowering it regressed - keep vendor value
    { QUSB2PHY_PORT_TUNE2,       0xB3 },   //                       1
    { QUSB2PHY_PORT_TUNE3,       0x83 },   //                       2
    { QUSB2PHY_PORT_TUNE4,       0xC0 },   //                       3
    { QUSB2PHY_PORT_TEST2,       0x14 },   //                       4
    { QUSB2PHY_PLL_TUNE,         0x30 },   //                       5
    { QUSB2PHY_PLL_USER_CTL1,    0x79 },   //                       6
    { QUSB2PHY_PLL_USER_CTL2,    0x21 },   //                       7
    { QUSB2PHY_PORT_TUNE5,       0x08 },   // idx8: vendor 0x00, set RX_CNT_SQUELCH_EN
                                           // (bit3) = counter-debounced squelch, to
                                           // stop false host-disconnect mid-transfer
    { QUSB2PHY_PLL_PWR_CTL,      0x00 },   //                       9
    { QUSB2PHY_PLL_AUTOPGM_CTL1, 0x9F },   //                      10
  };
  UINTN  i;
  UINT32 Lock = 0, Cnt;

  // 1. Enable one-wait-state AHB2PHY access before writing PHY CSRs.
  MmioWrite32 (AHB2PHY_TOP_CFG, 0x11);

  // 2. Hard reset the QUSB2 HS PHY via GCC block-async-reset.
  MmioOr32  (GCC_QUSB2PHY_PRIM_BCR, GCC_BLK_ARES_BIT);
  gBS->Stall (100);
  MmioAnd32 (GCC_QUSB2PHY_PRIM_BCR, ~GCC_BLK_ARES_BIT);
  gBS->Stall (100);

  // 3. Power down PHY, program tune/PLL table, power up.
  MmioOr32 (QUSB2PHY_PORT_POWERDOWN, QUSB2PHY_POWERDOWN_BIT);
  for (i = 0; i < ARRAY_SIZE (PhyCfg); i++)
    MmioWrite32 (PhyCfg[i].Addr, PhyCfg[i].Val);

  // Apply the per-chip HSTX_TRIM calibration from the QFPROM fuse into
  // TUNE2[7:4] (vendor: usb_shared_hs_phy_init).  This tunes the HS transmit
  // amplitude; leaving the generic table value causes marginal HS signalling
  // and intermittent transaction errors during enumeration.
  {
    UINT32 Fuse = (MmioRead32 (QFPROM_CALIB_ROW11_LSB) & QFPROM_HSTX_TRIM_BMSK)
                  >> QFPROM_HSTX_TRIM_SHFT;
    if (Fuse) {
      UINT32 T2 = MmioRead32 (QUSB2PHY_PORT_TUNE2) & ~QUSB2PHY_TUNE2_HSTX_BMSK;
      T2 |= ((Fuse - QUSB_HSTX_TRIM_OFFSET) << QUSB2PHY_TUNE2_HSTX_SHFT)
            & QUSB2PHY_TUNE2_HSTX_BMSK;
      MmioWrite32 (QUSB2PHY_PORT_TUNE2, T2);
      DEBUG ((EFI_D_INFO, "PlatinaUsbHostDxe: HSTX_TRIM fuse=0x%x TUNE2=0x%02x\n",
              Fuse, T2));
    } else {
      DEBUG ((EFI_D_INFO, "PlatinaUsbHostDxe: HSTX_TRIM fuse=0 (use default)\n"));
    }
  }

  MmioAnd32 (QUSB2PHY_PORT_POWERDOWN, ~QUSB2PHY_POWERDOWN_BIT);

  // 4. Recommended ~88us PLL lock delay, then poll PLL_STATUS (~1ms max).
  gBS->Stall (100);
  for (Cnt = 0; Cnt < 200; Cnt++) {
    Lock = MmioRead32 (QUSB2PHY_PLL_STATUS_REG) & QUSB2PHY_PLL_LOCK_BIT;
    if (Lock) break;
    gBS->Stall (5);
  }

  DEBUG ((EFI_D_INFO,
          "PlatinaUsbHostDxe: HS PHY init PLL_STATUS=0x%02x lock=%d cnt=%d\n",
          MmioRead32 (QUSB2PHY_PLL_STATUS_REG), Lock ? 1 : 0, Cnt));

  return Lock ? EFI_SUCCESS : EFI_DEVICE_ERROR;
}

// ---- GENERAL_CFG HS-only sequence (verbatim from Qualcomm UsbConfigUsbCores.c)
// Ref: SynopsysInitCommon(), "HS only: if operating without the SS PHY..."
STATIC VOID
SetHsOnlyGeneralCfg (VOID)
{
  UINT32 V;

  // a. PIPE_UTMI_CLK_DIS = 1  (disable PIPE clock path temporarily)
  MmioOr32 (QSCRATCH_GENERAL_CFG, GENERAL_CFG_PIPE_UTMI_CLK_DIS);
  // b. Wait 10 µs (Qualcomm: MICRO_STALL_UNITS(10))
  gBS->Stall (10);
  // c. PIPE_UTMI_CLK_SEL = 1  (select UTMI clock as XHCI clock source)
  MmioOr32 (QSCRATCH_GENERAL_CFG, GENERAL_CFG_PIPE_UTMI_CLK_SEL);
  // d. PIPE3_PHYSTATUS_SW = 1 (enable SW override of SS PHY status)
  MmioOr32 (QSCRATCH_GENERAL_CFG, GENERAL_CFG_PIPE3_PHYSTATUS_SW);
  // e. PIPE3_SET_PHYSTATUS_SW = 0
  //    "When PIPE3_PHYSTATUS is high, Setting PIPE3_SET_PHYSTATUS_SW asserts
  //     the PIPE_PHYSTATUS controller input - so clear PHY status here"
  //    Clearing this tells DWC3: SS PHY PHYSTATUS = 0 (PHY is 'ok', no stall)
  V  = MmioRead32 (QSCRATCH_GENERAL_CFG);
  V &= ~GENERAL_CFG_PIPE3_SET_PHYSTATUS_SW;
  MmioWrite32 (QSCRATCH_GENERAL_CFG, V);
  // f. Wait 10 µs
  gBS->Stall (10);
  // g. PIPE_UTMI_CLK_DIS = 0  (re-enable clock path - now using UTMI)
  MmioAnd32 (QSCRATCH_GENERAL_CFG, ~(UINT32)GENERAL_CFG_PIPE_UTMI_CLK_DIS);

  DEBUG ((EFI_D_INFO, "PlatinaUsbHostDxe: GENERAL_CFG=0x%08X\n",
          MmioRead32 (QSCRATCH_GENERAL_CFG)));
}

// ---- PORTSC decoder ---------------------------------------------------------
// Decodes an XHCI PORTSC value: CCS (connect), PED (enabled), PR (resetting),
// PP (port power), PLS (link state), Spd (1=FS 2=LS 3=HS 4=SS), CSC (connect
// change).  Used to see WHICH root port (P0/SS vs P1/HS) a device lands on and
// where the link gets stuck.
STATIC VOID
PrintPortsc (
  IN CONST CHAR16  *Tag,
  IN UINT32         V
  )
{
  STATIC CONST CHAR16 *Pls[16] = {
    L"U0",       L"U1",       L"U2",   L"U3susp",
    L"Disabled", L"RxDetect", L"Inact",L"Polling",
    L"Recov",    L"HotRst",   L"Compl",L"Test",
    L"?12",      L"?13",      L"?14",  L"Resume"
  };
  STATIC CONST CHAR16 *Spd[8] = {
    L"none", L"FS", L"LS", L"HS", L"SS", L"?5", L"?6", L"?7"
  };

  Print (L"%s=0x%08x CCS=%d PED=%d PR=%d PP=%d PLS=%s Spd=%s CSC=%d\n",
         Tag, V,
         V & 1, (V >> 1) & 1, (V >> 4) & 1, (V >> 9) & 1,
         Pls[(V >> 5) & 0xF], Spd[(V >> 10) & 0x7], (V >> 17) & 1);
}

// ---- ReadyToBoot debug callback ---------------------------------------------
STATIC VOID EFIAPI
UsbDebugReadyToBoot (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  UINT8   CapLen;
  UINT16  HciVer;
  UINT32  UsbCmd=0, UsbSts=0, PortSc1=0, PortSc2=0;
  UINT32  Gctl, Phycfg, Pipectl, QsGenCfg, QsHsCtrl;
  UINT32  HcsP1=0, HccP1=0;
  UINTN   NumUsbIo=0, NumTextIn=0, NumUsb2Hc=0;
  EFI_GUID UsbIoGuid  = EFI_USB_IO_PROTOCOL_GUID;
  EFI_GUID TextInGuid = EFI_SIMPLE_TEXT_INPUT_PROTOCOL_GUID;
  EFI_GUID Usb2HcGuid = EFI_USB2_HC_PROTOCOL_GUID;
  UINT8   OtgEn=0, PhyPllSts=0;

  // Read registers
  Gctl    = MmioRead32 (DWC3_GCTL);
  Phycfg  = MmioRead32 (DWC3_GUSB2PHYCFG);
  Pipectl = MmioRead32 (DWC3_GUSB3PIPECTL);
  QsGenCfg= MmioRead32 (QSCRATCH_GENERAL_CFG);
  QsHsCtrl= MmioRead32 (QSCRATCH_HS_PHY_CTRL);
  CapLen  = MmioRead8  (USB30_PRIM_BASE + 0x00);
  HciVer  = MmioRead16 (USB30_PRIM_BASE + 0x02);
  HcsP1   = MmioRead32 (USB30_PRIM_BASE + 0x04);
  HccP1   = MmioRead32 (USB30_PRIM_BASE + 0x10);

  if (CapLen >= 0x10 && CapLen <= 0x80) {
    UsbCmd  = MmioRead32 (USB30_PRIM_BASE + CapLen + 0x00);
    UsbSts  = MmioRead32 (USB30_PRIM_BASE + CapLen + 0x04);
    PortSc1 = MmioRead32 (USB30_PRIM_BASE + CapLen + 0x400);
    PortSc2 = MmioRead32 (USB30_PRIM_BASE + CapLen + 0x410);
  }

  // Re-apply QSCRATCH settings in case HCRST cleared them
  MmioOr32 (QSCRATCH_HS_PHY_CTRL, UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL);
  QsHsCtrl = MmioRead32 (QSCRATCH_HS_PHY_CTRL);

  // Re-apply GENERAL_CFG if CLK_SEL was cleared by HCRST
  if (!(QsGenCfg & GENERAL_CFG_PIPE_UTMI_CLK_SEL)) {
    DEBUG ((EFI_D_WARN, "PlatinaUsbHostDxe: GENERAL_CFG CLK_SEL lost! Re-applying.\n"));
    SetHsOnlyGeneralCfg ();
  }
  QsGenCfg = MmioRead32 (QSCRATCH_GENERAL_CFG);

  // Protocol handle counts
  gBS->LocateHandleBuffer (ByProtocol, &UsbIoGuid,  NULL, &NumUsbIo,  NULL);
  gBS->LocateHandleBuffer (ByProtocol, &TextInGuid, NULL, &NumTextIn, NULL);
  gBS->LocateHandleBuffer (ByProtocol, &Usb2HcGuid, NULL, &NumUsb2Hc, NULL);

  // PM660 OTG status and QUSB2 PHY PLL
  SpmiReadByte (0, 0x1140, &OtgEn);
  PhyPllSts = MmioRead8 (QUSB2PHY_PRIM_BASE + QUSB2PHY_PLL_STATUS);

  // Wait 500 ms then re-read ports
  gBS->Stall (500000);
  if (CapLen >= 0x10 && CapLen <= 0x80) {
    PortSc1 = MmioRead32 (USB30_PRIM_BASE + CapLen + 0x400);
    PortSc2 = MmioRead32 (USB30_PRIM_BASE + CapLen + 0x410);
    UsbSts  = MmioRead32 (USB30_PRIM_BASE + CapLen + 0x04);
  }
  NumUsbIo = NumTextIn = 0;
  gBS->LocateHandleBuffer (ByProtocol, &UsbIoGuid,  NULL, &NumUsbIo,  NULL);
  gBS->LocateHandleBuffer (ByProtocol, &TextInGuid, NULL, &NumTextIn, NULL);

  // Print debug screen
  gST->ConOut->SetAttribute (gST->ConOut, EFI_WHITE | EFI_BACKGROUND_BLACK);
  Print (L"\n\n====== USB DEBUG (8s) ======\n");
  Print (L"GCTL        =0x%08x PRTCAP=%d(want1)\n", Gctl, (Gctl>>12)&3);
  Print (L"GUSB2PHYCFG =0x%08x SUSP=%d LPM=%d\n",
         Phycfg, (Phycfg>>6)&1, (Phycfg>>8)&1);
  Print (L"GUSB3PIPECTL=0x%08x SUSPHY=%d SS_PHYRST(b24)=%d\n",
         Pipectl, (Pipectl>>17)&1, (Pipectl>>24)&1);
  Print (L"GENERAL_CFG =0x%08x CLK_SEL(b0)=%d PHYST_SW(b3)=%d\n",
         QsGenCfg, QsGenCfg&1, (QsGenCfg>>3)&1);
  Print (L"  CLK_DIS(b8)=%d SET_PHYST(b9)=%d\n",
         (QsGenCfg>>8)&1, (QsGenCfg>>9)&1);
  Print (L"HS_PHY_CTRL =0x%08x VBUS(b20)=%d SESSVLD(b28)=%d\n",
         QsHsCtrl, (QsHsCtrl>>20)&1, (QsHsCtrl>>28)&1);
  Print (L"HCSPARAMS1  =0x%08x MaxPorts=%d\n", HcsP1, HcsP1>>24);
  Print (L"HCCPARAMS1  =0x%08x PPC=%d\n",      HccP1, (HccP1>>3)&1);
  Print (L"CAPLEN=0x%02x HCIVERSION=0x%04x\n", CapLen, HciVer);
  Print (L"USBCMD=0x%08x USBSTS=0x%08x\n",     UsbCmd, UsbSts);
  PrintPortsc (L"P0/SS", PortSc1);
  PrintPortsc (L"P1/HS", PortSc2);
  Print (L"PM660 OTG=0x%02x PHY_PLL=0x%02x lock(b5)=%d\n",
         OtgEn, PhyPllSts, (PhyPllSts >> 5) & 1);
  Print (L"USB2HC=%d UsbIo=%d TextIn=%d\n",
         NumUsb2Hc, NumUsbIo, NumTextIn);

  // Live sampling: re-read both root ports for ~15 s so you can plug the
  // keyboard NOW and watch which port (P0/SS phantom vs P1/HS) sees the
  // connect (CCS 0->1), what speed it negotiates, and where PLS gets stuck.
  Print (L"-- LIVE (plug device now, 15s) --\n");
  {
    UINTN  k;
    UINT32 P1, P2;
    for (k = 0; k < 30; k++) {
      if (CapLen >= 0x10 && CapLen <= 0x80) {
        P1 = MmioRead32 (USB30_PRIM_BASE + CapLen + 0x400);
        P2 = MmioRead32 (USB30_PRIM_BASE + CapLen + 0x410);
        PrintPortsc (L"P0/SS", P1);
        PrintPortsc (L"P1/HS", P2);
      }
      gBS->Stall (500000); // 0.5 s per sample
    }
  }

  // Final handle counts (did a UsbIo / TextIn binding appear?).
  NumUsbIo = NumTextIn = 0;
  gBS->LocateHandleBuffer (ByProtocol, &UsbIoGuid,  NULL, &NumUsbIo,  NULL);
  gBS->LocateHandleBuffer (ByProtocol, &TextInGuid, NULL, &NumTextIn, NULL);
  Print (L"final UsbIo=%d TextIn=%d\n", NumUsbIo, NumTextIn);
  Print (L"============================\n");

  gBS->Stall (5000000); // 5 s hold
}

// ---- Driver entry -----------------------------------------------------------
EFI_STATUS
EFIAPI
PlatinaUsbHostDxeEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS Status;
  EFI_HANDLE Handle = NULL;
  EFI_EVENT  Event;
  UINTN      i, Id;
  UINT32     Gctl;
  UINT8      Val;

  DEBUG ((EFI_D_INFO, "PlatinaUsbHostDxe: entry\n"));

  // 1. Locate SPMI and Clock protocols
  Status = gBS->LocateProtocol (&mSpmiGuid,  NULL, (VOID **)&mSpmi);
  if (EFI_ERROR (Status)) {
    DEBUG ((EFI_D_ERROR, "PlatinaUsbHostDxe: SPMI not found: %r\n", Status));
    return Status;
  }
  Status = gBS->LocateProtocol (&mClockGuid, NULL, (VOID **)&mClock);
  if (EFI_ERROR (Status)) {
    DEBUG ((EFI_D_ERROR, "PlatinaUsbHostDxe: Clock not found: %r\n", Status));
    return Status;
  }

  // 2. USB power domain
  if (!EFI_ERROR (mClock->GetClockPowerDomainID (mClock, "VDD_USB_30", &Id)))
    mClock->EnableClockPowerDomain (mClock, Id);

  // 3. Enable USB clocks (ref: Qualcomm Usb30EnCoreClocks)
  for (i = 0; i < ARRAY_SIZE (mClks); i++) {
    if (!EFI_ERROR (mClock->GetClockID (mClock, mClks[i].Name, &Id))) {
      if (mClks[i].Freq > 0) {
        UINT32 G = 0;
        mClock->SetClockFreqHz (mClock, Id, mClks[i].Freq, AT_LEAST, &G);
      }
      mClock->EnableClock (mClock, Id);
    }
  }

  // 3a. Hard-reset the DWC3 link + PHYs so we start host bring-up from a clean
  //     state instead of ABL's leftover device-mode configuration.
  ResetUsb30Link ();

  // 3b. Initialise the QUSB2 HS PHY (program tune/PLL table + lock PLL).
  //     ABL leaves the PHY in device-mode config; without this the port never
  //     detects a downstream connect, so devices get VBUS but don't enumerate.
  Status = InitHsUsbPhy ();
  if (EFI_ERROR (Status))
    DEBUG ((EFI_D_WARN, "PlatinaUsbHostDxe: HS PHY PLL did not lock: %r\n", Status));

  // 4. Switch DWC3 to host mode (ref: Qualcomm SynopsysInitHostConfig)
  //    Clear PRTCAPDIR then set HOST + U2EXIT_LFPS
  Gctl  = MmioRead32 (DWC3_GCTL);
  Gctl &= ~GCTL_PRTCAPDIR_MASK;
  Gctl |=  GCTL_PRTCAPDIR_HOST | GCTL_U2EXIT_LFPS;
  MmioWrite32 (DWC3_GCTL, Gctl);
  DEBUG ((EFI_D_INFO, "PlatinaUsbHostDxe: GCTL=0x%08X\n",
          MmioRead32 (DWC3_GCTL)));

  // 5. Do NOT assert the DWC3 GUSB2PHYCFG.PHYSOFTRST here.
  //
  //    The HS PHY is already fully (re)initialised in step 3b via the GCC
  //    block-async-reset + tune/PLL register table (InitHsUsbPhy), exactly as
  //    the Qualcomm source does.  The DWC3-level PHYSOFTRST, in contrast,
  //    resets the PHY's internal state including the PLL WITHOUT reprogramming
  //    it, so PHY_PLL_STS would drop to 0x00 => no UTMI clock => XHCI freeze.

  // 6. GUSB3PIPECTL: suspend SS PHY at DWC3 level.
  //    With PIPE_UTMI_CLK_SEL=1 (step 7), XHCI uses UTMI clock, so the SS
  //    PIPE clock is not needed.  Suspending SS PHY prevents DWC3 from trying
  //    SuperSpeed enumeration which would stall without a proper SS PHY.
  MmioOr32 (DWC3_GUSB3PIPECTL, BIT17 /* SUSPHY */);
  DEBUG ((EFI_D_INFO, "PlatinaUsbHostDxe: GUSB3PIPECTL=0x%08X\n",
          MmioRead32 (DWC3_GUSB3PIPECTL)));

  // 7. QSCRATCH_GENERAL_CFG: HS-only clock switching sequence.
  //    Taken verbatim from Qualcomm SynopsysInitCommon in UsbConfigUsbCores.c.
  //    HWIO bitmasks verified from HalusbHWIO.h.
  SetHsOnlyGeneralCfg ();

  // 8. QSCRATCH_HS_PHY_CTRL: assert VBUS valid.
  //    Tells the QUSB2 PHY (via QSCRATCH) that VBUS is present.
  //    Required for PHY to enable host pull-down resistors on D+/D-.
  MmioOr32 (QSCRATCH_HS_PHY_CTRL, UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL);
  DEBUG ((EFI_D_INFO, "PlatinaUsbHostDxe: HS_PHY_CTRL=0x%08X\n",
          MmioRead32 (QSCRATCH_HS_PHY_CTRL)));

  // 8b. GUSB2PHYCFG: for host-mode FS/LS, clear ENBLSLPM (bit8, L1/LPM sleep)
  //     and SUSPHY (bit6, PHY suspend).  ABL/DWC3 reset leaves ENBLSLPM=1
  //     (seen as GUSB2PHYCFG=0x2500); with it set the QUSB2 PHY gates its
  //     UTMI clock on idle, so a low/full-speed device addresses fine (OUT/
  //     SETUP works) but the first GET_DESCRIPTOR IN data stage returns a
  //     USB TRANSACTION_ERROR (CC=4).  Host mode must keep the PHY awake.
  MmioAnd32 (DWC3_GUSB2PHYCFG, ~(UINT32)(GUSB2PHYCFG_ENBLSLPM | GUSB2PHYCFG_SUSPHY));
  DEBUG ((EFI_D_INFO, "PlatinaUsbHostDxe: GUSB2PHYCFG=0x%08X\n",
          MmioRead32 (DWC3_GUSB2PHYCFG)));

  // 9. DWC3 host config (ref: Qualcomm SynopsysInitHostConfig)
  // 9a. Enable Wake on Connect for both ports (XHCI PORTSC bit20)
  MmioOr32 (XHCI_PORTSC_SS, PORTSC_WCE);
  MmioOr32 (XHCI_PORTSC_HS, PORTSC_WCE);
  // 9b. GRXTHRCFG: RX threshold (case 8000615753 values from Qualcomm source)
  //     USBMAXRXBURSTSIZE=3 (bits[21:19]), USBRXPKTCNT=3 (bits[16:10]),
  //     USBRXPKTCNTSEL=1 (bit29)
  MmioOr32 (DWC3_GRXTHRCFG,
            (3UL << 19) | (3UL << 10) | BIT29);
  // 9c. GSBUSCFG1: PIPETRANSLIMIT=0xE (bits[11:8]), EN1KPAGE=1 (bit12)
  MmioOr32 (DWC3_GSBUSCFG1,
            (0xEUL << 8) | BIT12);
  // 9d. GSBUSCFG0: burst settings
  MmioOr32 (DWC3_GSBUSCFG0, 0xFE);

  // 10. Enable VBUS via PM660 OTG boost converter (5V for USB-A host port)
  SpmiRMW (0, 0x1153, 0x02, 0x00);   // OTG_CFG: clear hiZ
  SpmiRMW (0, 0x1151, 0x03, 0x02);   // OTG_CTL1: OTG mode
  SpmiRMW (0, 0x1152, 0x07, 0x03);   // OTG_CTL2
  SpmiRMW (0, 0x1368, 0x06, 0x02);   // VBUS source select
  SpmiRMW (0, 0x1140, 0x01, 0x01);   // OTG_EN: enable VBUS boost
  SpmiReadByte (0, 0x1140, &Val);
  DEBUG ((EFI_D_INFO, "PlatinaUsbHostDxe: PM660 OTG_EN=0x%02x\n", Val));

  // 11. Wait 500 ms for VBUS to stabilise and PHY to assert host pull-downs
  gBS->Stall (500000);

  // 12. Register USB30 as NonDiscoverable XHCI controller
  Status = RegisterNonDiscoverableMmioDevice (
             NonDiscoverableDeviceTypeXhci,
             NonDiscoverableDeviceDmaTypeNonCoherent,
             NULL, &Handle, 1,
             (UINTN)USB30_PRIM_BASE,
             (UINTN)USB30_MMIO_SIZE);
  if (EFI_ERROR (Status)) {
    DEBUG ((EFI_D_ERROR, "PlatinaUsbHostDxe: Register failed: %r\n", Status));
    return Status;
  }
  DEBUG ((EFI_D_INFO, "PlatinaUsbHostDxe: XHCI registered OK\n"));

  // 13. ReadyToBoot debug event
  Status = gBS->CreateEventEx (
                  EVT_NOTIFY_SIGNAL, TPL_CALLBACK,
                  UsbDebugReadyToBoot, NULL,
                  &gEfiEventReadyToBootGuid, &Event);
  if (EFI_ERROR (Status))
    DEBUG ((EFI_D_WARN, "PlatinaUsbHostDxe: CreateEventEx: %r\n", Status));

  return EFI_SUCCESS;
}
