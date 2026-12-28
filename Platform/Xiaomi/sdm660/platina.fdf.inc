// per-device BSP DXEs

// Hardware keys (Vol +/-, Power) -> SimpleTextInput for SimpleInit menu nav.
// PlatinaKeypadDxe reads the PMIC button registers directly over SPMI; it does
// not pull in the proprietary PmicDxe (which re-inits PMIC regulators/WLED and
// blanks the display) or ButtonsDxe (which only works via PmicDxe's protocols).
INF Platform/Xiaomi/sdm660/platina/PlatinaKeypadDxe/PlatinaKeypadDxe.inf

// ACPI Tables
FILE FREEFORM = 7E374E25-8E01-4FEE-87F2-390C23C606CD {
  SECTION RAW = Platform/Xiaomi/sdm660/AcpiTables/platina/DSDT.aml
  SECTION RAW = Silicon/Qualcomm/sdm660/AcpiTables/BuiltIn/CSRT.aml
  SECTION RAW = Silicon/Qualcomm/sdm660/AcpiTables/BuiltIn/DBG2.aml
  SECTION RAW = Silicon/Qualcomm/sdm660/AcpiTables/BuiltIn/FACS.aml
  SECTION RAW = Silicon/Qualcomm/sdm660/AcpiTables/BuiltIn/FADT.aml
  SECTION RAW = Silicon/Qualcomm/sdm660/AcpiTables/BuiltIn/GTDT.aml
  SECTION RAW = Silicon/Qualcomm/sdm660/AcpiTables/BuiltIn/MADT.aml
  SECTION RAW = Silicon/Qualcomm/sdm660/AcpiTables/BuiltIn/MCFG.aml
  SECTION UI = "AcpiTables"
}

// Mainline device tree blob
