// Platina SDCC1. Match the ARM64 model in AistopGit/sdhc-SDM660
// (5160a32f) and keep the original controller ID as a compatible ID.
Device (SDC1)
{
    Name (_HID, "QCOMF294")
    Name (_CID, "QCOM24BF")
    Name (_UID, Zero)
    Name (_CCA, Zero)

    Method (_CRS, 0, NotSerialized)
    {
        Name (RBUF, ResourceTemplate ()
        {
            // platina.dtb /soc/sdhci@c0c4000: hc_mem only, excluding cmdq_mem.
            // Vendor power control registers extend through offset 0x24C.
            Memory32Fixed (ReadWrite, 0x0C0C4000, 0x00001000)
            // hc_irq is SPI 110 (GIC INTID 142). The miniport polls pwr_irq.
            Interrupt (ResourceConsumer, Level, ActiveHigh, Exclusive, ,, )
            {
                0x0000008E,
            }
        })
        Return (RBUF)
    }

    Device (EMMC)
    {
        Method (_ADR, 0, NotSerialized)
        {
            Return (0x08)
        }

        Method (_RMV, 0, NotSerialized)
        {
            Return (Zero)
        }
    }

    Method (_DIS, 0, NotSerialized)
    {
    }

    Method (_STA, 0, NotSerialized)
    {
        Return (0x0F)
    }
}
