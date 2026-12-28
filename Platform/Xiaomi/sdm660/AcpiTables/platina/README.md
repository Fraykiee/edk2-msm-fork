# Platina eMMC test

Only platina uses this DSDT. The SDC1 override targets the ARM64 model in
[Aistop SDHC](https://github.com/AistopGit/sdhc-SDM660/blob/5160a32f779392a3521b87e7d1acb3e1cc2967bd/sdhc.inx).
The Windows driver package must be supplied separately. This change does
not initialize clocks or regulators and has not been tested on hardware.

## Rebuild the table

Run from the repository root with iASL (tested with 20200925). The normal
firmware build packages the checked-in AML.

```sh
(
    set -eu
    board=Platform/Xiaomi/sdm660/AcpiTables/platina
    tmp=$(mktemp -d)
    trap 'rm -rf "$tmp"' EXIT
    cp Silicon/Qualcomm/sdm660/AcpiTables/DSDT/*.asl "$tmp/"
    cp "$board/emmc.asl" "$tmp/"
    (cd "$tmp" && iasl -ve dsdt.asl)
    cp "$tmp/DSDT.aml" "$board/DSDT.aml"
)
```

## Validate on hardware

Keep the same BCD and WinPE image for both firmware builds. Check that
Windows enumerates ACPI\QCOMF294, selects the intended driver, and sees
the internal disk with `diskpart` → `list disk`. Avoid writes during this test.
If WinPE fails before its shell appears, record the whole error screen,
including any file path. A boot error alone does not establish an eMMC fault.

For a control build, restore the DSDT line in platina.fdf.inc to
`SECTION RAW = Silicon/Qualcomm/sdm660/AcpiTables/DSDT/DSDT.aml`.
