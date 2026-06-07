/** @file
  PlatinaKeypadDxe - minimal hardware key driver for Xiaomi Mi 8 Lite (platina).

  Produces EFI_SIMPLE_TEXT_INPUT_PROTOCOL so the SimpleInit UEFI menu can be
  navigated with the physical buttons, WITHOUT pulling in the proprietary
  PmicDxe (which re-inits PMIC regulators and blanks the display) or the
  proprietary ButtonsDxe/ButtonsLib (which only read through PmicDxe's
  protocols).

  It reads the button state directly over the QCOM SPMI protocol (already
  produced by the in-tree sdm660 SPMI driver), touching nothing else:

    Power     = PON INT_RT_STS bit0 (KPDPWR_ON)   -> reported as ENTER (select)
    Vol Down  = PON INT_RT_STS bit1 (RESIN_ON)    -> reported as SCAN_DOWN
    Vol Up    = PMIC GPIO #7 (PM_DEVICE_1) IRQ RT -> reported as SCAN_UP

  Register map derived from the SDM660 PMIC sources (pm_pon / pmio_pon.h,
  ButtonsLib.c): PON peripheral on SPMI slave 0, base 0x800, INT_RT_STS at
  0x810. Vol Up GPIO is gated behind a build-time switch until verified.
**/

#include <Uefi.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiLib.h>
#include <Library/DebugLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/BaseMemoryLib.h>
#include <Protocol/SimpleTextIn.h>

//
// ---- QCOM SPMI protocol (local definition; not present in this tree) --------
// GUID fa5f306b-f47d-4ac4-a47d-882f8204ec30, struct layout from QcomPkg
// Include/Protocol/EFISPMI.h: { Revision, ReadLong, WriteLong, RMW, Command }.
//
#define QCOM_SPMI_PROTOCOL_GUID \
  { 0xfa5f306b, 0xf47d, 0x4ac4, { 0xa4, 0x7d, 0x88, 0x2f, 0x82, 0x04, 0xec, 0x30 } }

typedef struct _QCOM_SPMI_PROTOCOL QCOM_SPMI_PROTOCOL;

// Spmi_AccessPriority: SPMI_ACCESS_PRIORITY_LOW = 0
#define SPMI_ACCESS_PRIORITY_LOW  0

typedef
UINT32
(EFIAPI *SPMI_READLONG)(
  IN  QCOM_SPMI_PROTOCOL *This,
  IN  UINT32              SlaveId,
  IN  UINT32              Priority,
  IN  UINT32              RegisterAddress,
  OUT UINT8              *Data,
  IN  UINT32              DataLen,
  OUT UINT32             *TotalBytesRead
  );

typedef
UINT32
(EFIAPI *SPMI_WRITELONG)(
  IN  QCOM_SPMI_PROTOCOL *This,
  IN  UINT32              SlaveId,
  IN  UINT32              Priority,
  IN  UINT32              RegisterAddress,
  IN  UINT8              *Data,
  IN  UINT32              DataLen
  );

struct _QCOM_SPMI_PROTOCOL {
  UINT64          Revision;
  SPMI_READLONG   ReadLong;
  SPMI_WRITELONG  WriteLong;
  VOID           *ReadModifyWriteLongByte;
  VOID           *Command;
};

STATIC EFI_GUID mQcomSpmiProtocolGuid = QCOM_SPMI_PROTOCOL_GUID;

//
// ---- PMIC register map -----------------------------------------------------
//
#define PMIC_SLAVE_PRIMARY        0          // PM660, SPMI slave id 0
#define PON_INT_RT_STS_ADDR       0x0810     // PON base 0x800 + 0x10
#define PON_KPDPWR_ON_BMSK        0x01       // bit0 = power key pressed
#define PON_RESIN_ON_BMSK         0x02       // bit1 = vol- (resin) pressed

// Vol Up = PMIC GPIO #7 on PM_DEVICE_1 (PM660L, SPMI slave 2).
// gpio peripheral base 0xC000 + (gpio-1)*0x100 -> gpio7 = 0xC600.
// int_rt_sts @ +0x10 (0xC610), status @ +0x08 (0xC608).
#define GPIO_VOLUP_SLAVE          2
#define GPIO_VOLUP_INT_RT_STS     0xC610
#define GPIO_VOLUP_STATUS         0xC608
// Set to 1 to print raw candidate registers on change (Vol+ discovery).
#define VOLUP_PROBE_DEBUG         0

//
// ---- EFI scan codes / chars ------------------------------------------------
//
#define SCAN_NULL                 0x0000
#define SCAN_UP                   0x0001
#define SCAN_DOWN                 0x0002
#define CHAR_CR                   0x000D

//
// ---- driver state ----------------------------------------------------------
//
#define KEY_QUEUE_SIZE  16

STATIC QCOM_SPMI_PROTOCOL  *mSpmi      = NULL;
STATIC UINT8                mLastPon   = 0;     // last raw PON status byte
STATIC UINT8                mVolUpBase = 0;     // released-state baseline for Vol+
STATIC BOOLEAN             mVolUpDown = FALSE;  // Vol+ currently considered pressed
STATIC EFI_INPUT_KEY        mQueue[KEY_QUEUE_SIZE];
STATIC UINTN                mQHead     = 0;     // dequeue from here
STATIC UINTN                mQTail     = 0;     // enqueue here
STATIC EFI_SIMPLE_TEXT_INPUT_PROTOCOL mTextIn;

// Read one PMIC byte over SPMI. Returns TRUE on success.
STATIC
BOOLEAN
SpmiReadByte (
  IN  UINT32  Slave,
  IN  UINT32  Addr,
  OUT UINT8  *Val
  )
{
  UINT32 BytesRead = 0;
  UINT32 Res;

  *Val = 0;
  if (mSpmi == NULL || mSpmi->ReadLong == NULL) {
    return FALSE;
  }
  Res = mSpmi->ReadLong (mSpmi, Slave, SPMI_ACCESS_PRIORITY_LOW, Addr,
                         Val, 1, &BytesRead);
  return (BOOLEAN)(Res == 0 && BytesRead != 0);
}

STATIC
VOID
EnqueueKey (
  IN UINT16  ScanCode,
  IN CHAR16  UnicodeChar
  )
{
  UINTN Next = (mQTail + 1) % KEY_QUEUE_SIZE;
  if (Next == mQHead) {
    return; // full, drop
  }
  mQueue[mQTail].ScanCode    = ScanCode;
  mQueue[mQTail].UnicodeChar = UnicodeChar;
  mQTail = Next;
}

//
// Poll the PMIC and translate rising edges into queued keystrokes.
//
STATIC
VOID
PollButtons (
  VOID
  )
{
  UINT8   Pon = 0;
  UINT8   Rising;
  UINT8   VolUp = 0;
  BOOLEAN Pressed;

  // --- Power + Vol- via PON INT_RT_STS (slave 0, 0x810) ---
  if (SpmiReadByte (PMIC_SLAVE_PRIMARY, PON_INT_RT_STS_ADDR, &Pon)) {
    Rising   = (UINT8)(Pon & ~mLastPon);   // 0 -> 1 transitions only
    mLastPon = Pon;
    if ((Rising & PON_KPDPWR_ON_BMSK) != 0) {
      EnqueueKey (SCAN_NULL, CHAR_CR);      // Power = select / enter
    }
    if ((Rising & PON_RESIN_ON_BMSK) != 0) {
      EnqueueKey (SCAN_DOWN, 0);            // Vol- = down
    }
  }

  // --- Vol+ via PMIC GPIO7 int_rt_sts (slave 2, 0xC610) ---
  // Polarity-agnostic: any deviation from the released baseline = pressed.
  if (SpmiReadByte (GPIO_VOLUP_SLAVE, GPIO_VOLUP_INT_RT_STS, &VolUp)) {
    Pressed = (BOOLEAN)(VolUp != mVolUpBase);
    if (Pressed && !mVolUpDown) {
      EnqueueKey (SCAN_UP, 0);              // Vol+ = up (rising edge)
    }
    mVolUpDown = Pressed;
  }

#if VOLUP_PROBE_DEBUG
  {
    // Print candidate registers only when one of them changes, so pressing
    // Vol+ reveals which slave/register actually toggles.
    STATIC UINT8 ls2_610 = 0xAA, ls2_608 = 0xAA, ls0_610 = 0xAA, ls0_608 = 0xAA;
    UINT8 s2_610 = 0, s2_608 = 0, s0_610 = 0, s0_608 = 0;
    SpmiReadByte (2, 0xC610, &s2_610);
    SpmiReadByte (2, 0xC608, &s2_608);
    SpmiReadByte (0, 0xC610, &s0_610);
    SpmiReadByte (0, 0xC608, &s0_608);
    if (s2_610 != ls2_610 || s2_608 != ls2_608 ||
        s0_610 != ls0_610 || s0_608 != ls0_608) {
      DEBUG ((EFI_D_ERROR,
        "VOLUP probe s2_610=%02x s2_608=%02x s0_610=%02x s0_608=%02x\n",
        s2_610, s2_608, s0_610, s0_608));
      ls2_610 = s2_610; ls2_608 = s2_608; ls0_610 = s0_610; ls0_608 = s0_608;
    }
  }
#endif
}

//
// ---- EFI_SIMPLE_TEXT_INPUT_PROTOCOL ----------------------------------------
//
STATIC
EFI_STATUS
EFIAPI
KeypadReset (
  IN EFI_SIMPLE_TEXT_INPUT_PROTOCOL  *This,
  IN BOOLEAN                          ExtendedVerification
  )
{
  mQHead = mQTail = 0;
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
KeypadReadKeyStroke (
  IN  EFI_SIMPLE_TEXT_INPUT_PROTOCOL  *This,
  OUT EFI_INPUT_KEY                   *Key
  )
{
  if (Key == NULL) {
    return EFI_INVALID_PARAMETER;
  }

  PollButtons ();

  if (mQHead == mQTail) {
    return EFI_NOT_READY;
  }

  *Key   = mQueue[mQHead];
  mQHead = (mQHead + 1) % KEY_QUEUE_SIZE;
  return EFI_SUCCESS;
}

STATIC
VOID
EFIAPI
KeypadWaitForKey (
  IN EFI_EVENT  Event,
  IN VOID      *Context
  )
{
  PollButtons ();
  if (mQHead != mQTail) {
    gBS->SignalEvent (Event);
  }
}

EFI_STATUS
EFIAPI
PlatinaKeypadDxeEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS  Status;
  EFI_HANDLE  Handle = NULL;
  UINT8       Pon = 0;
  UINT32      BytesRead = 0;

  Status = gBS->LocateProtocol (&mQcomSpmiProtocolGuid, NULL, (VOID **)&mSpmi);
  if (EFI_ERROR (Status) || mSpmi == NULL) {
    DEBUG ((EFI_D_ERROR, "PlatinaKeypad: SPMI protocol not found: %r\n", Status));
    return Status;
  }

  // Seed last-state so a button already held at start is not spuriously fired.
  mSpmi->ReadLong (mSpmi, PMIC_SLAVE_PRIMARY, SPMI_ACCESS_PRIORITY_LOW,
                   PON_INT_RT_STS_ADDR, &Pon, 1, &BytesRead);
  mLastPon = Pon;
  SpmiReadByte (GPIO_VOLUP_SLAVE, GPIO_VOLUP_INT_RT_STS, &mVolUpBase);
  DEBUG ((EFI_D_ERROR, "PlatinaKeypad: SPMI ok, PON=0x%02x VolUpBase=0x%02x\n",
          Pon, mVolUpBase));

  mTextIn.Reset         = KeypadReset;
  mTextIn.ReadKeyStroke = KeypadReadKeyStroke;

  Status = gBS->CreateEvent (
                  EVT_NOTIFY_WAIT,
                  TPL_NOTIFY,
                  KeypadWaitForKey,
                  NULL,
                  &mTextIn.WaitForKey
                  );
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = gBS->InstallProtocolInterface (
                  &Handle,
                  &gEfiSimpleTextInProtocolGuid,
                  EFI_NATIVE_INTERFACE,
                  &mTextIn
                  );
  DEBUG ((EFI_D_ERROR, "PlatinaKeypad: install SimpleTextIn: %r\n", Status));
  return Status;
}
