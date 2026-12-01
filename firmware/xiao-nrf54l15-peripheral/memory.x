/* nRF54L15 application core, Secure mode, without a bootloader.
 * Application-core share of RRAM and SRAM; the rest is left to the FLPR core.
 * Reference: Zephyr dts/vendor/nordic/nrf54l15.dtsi (cpuapp_rram, cpuapp_sram).
 */
MEMORY
{
    FLASH : ORIGIN = 0x00000000, LENGTH = 1428K
    RAM   : ORIGIN = 0x20000000, LENGTH = 188K
}
