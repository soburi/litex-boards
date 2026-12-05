#!/usr/bin/env python3

#
# This file is part of LiteX-Boards.
#
# Copyright (c) 2022-2023 Icenowy Zheng <uwu@icenowy.me>
# Copyright (c) 2022-2024 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2023-2024 Gwenhael Goavec-Merou <gwenhael@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *
from migen.genlib.cdc import MultiReg
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *

from litex.soc.cores.clock.gowin_gw5a import GW5APLL
from litex.soc.integration.soc import *
from litex.soc.integration.builder import *
from litex.soc.cores.led import LedChaser, WS2812
from litex.soc.cores.gpio import GPIOIn
from litex.soc.cores.pwm import PWM
from litex.soc.cores.video import *

from liteeth.phy.gw5rgmii import LiteEthPHYRGMII

from litepcie.phy.gw5apciephy import GW5APCIEPHY

from litedram.modules import AS4C32M16, H5TQ4G63EFR, W9825G6KH6
from litedram.phy import GENSDRPHY, HalfRateGENSDRPHY
from litedram.phy import GW5DDRPHY
from litex.build.io import DDROutput

from litex_boards.platforms import sipeed_tang_mega_138k_pro

# CRG ----------------------------------------------------------------------------------------------

class _CRG(LiteXModule):
    def __init__(self, platform, sys_clk_freq, cpu_clk_freq=0,
        with_sdram     = False, sdram_rate="1:2",
        with_ddr3      = False, ddr3_rate="1:2",
        with_video_pll = False,
        with_pcie      = False,
        pcie_clk_freq  = 125e6,
        ):
        self.rst    = Signal()
        self.cd_sys = ClockDomain()
        if cpu_clk_freq:
            self.cd_cpu = ClockDomain()
        self.cd_por = ClockDomain()
        if with_sdram:
            if sdram_rate == "1:2":
                self.cd_sys2x    = ClockDomain()
                self.cd_sys2x_ps = ClockDomain()
            else:
                self.cd_sys_ps = ClockDomain()

        if with_ddr3:
            self.cd_init = ClockDomain()

            ddr3_nphases = int(ddr3_rate[-1])
            cd_ddr       = ClockDomain(f"sys{ddr3_nphases}x")
            cd_ddr_i     = ClockDomain(f"sys{ddr3_nphases}x_i")
            setattr(self, f"cd_sys{ddr3_nphases}x",   cd_ddr)
            setattr(self, f"cd_sys{ddr3_nphases}x_i", cd_ddr_i)

            self.stop  = Signal()
            self.reset = Signal()

        if with_pcie:
            self.cd_crg_pcie = ClockDomain()

        # Clk
        clk50 = platform.request("clk50")
        rst   = platform.request("rst")

        # Power on reset
        por_count = Signal(16, reset=2**16-1)
        por_done  = Signal()
        self.comb += self.cd_por.clk.eq(clk50)
        self.comb += por_done.eq(por_count == 0)
        # SoC reset request (rst: sys pulse, toggle to por): restart the power-on reset, the PLLs are
        # held in reset as after power-up (a sys pulse is too short for the GW5A PLLs).
        rst_toggle = Signal(reset_less=True)
        rst_por    = Signal()
        rst_por_d  = Signal()
        self.sync += If(self.rst, rst_toggle.eq(~rst_toggle))
        self.specials += MultiReg(rst_toggle, rst_por, "por")
        self.sync.por += [
            rst_por_d.eq(rst_por),
            If(rst_por != rst_por_d,
                por_count.eq(2**16-1),
            ).Elif(~por_done,
                por_count.eq(por_count - 1),
            ),
        ]

        # PLL
        self.pll = pll = GW5APLL(devicename=platform.devicename, device=platform.device, name="PLL")
        # GW5AST-138 PLL limits (Gowin UG306, section 2.3).
        pll.vco_freq_range = (650e6, 1300e6)
        self.comb += pll.reset.eq(~por_done | rst)
        pll.register_clkin(clk50, 50e6)
        if with_ddr3:
            # Keep the system and DDR clocks phase-aligned across the PHY stop/reset sequence.
            pll.create_clkout(cd_ddr_i, ddr3_nphases*sys_clk_freq)
        else:
            pll.create_clkout(self.cd_sys, sys_clk_freq)
        if cpu_clk_freq:
            pll.create_clkout(self.cd_cpu, cpu_clk_freq, with_reset=False)
        platform.toolchain.additional_cst_commands.append("INS_LOC \"PLL\" PLL_R[0]") # Magic incantation for Gowin-AE350 CPU :)

        # SDRAM clock
        if with_sdram:
            if sdram_rate == "1:2":
                pll.create_clkout(self.cd_sys2x,    2*sys_clk_freq)
                pll.create_clkout(self.cd_sys2x_ps, 2*sys_clk_freq, phase=180)
                sdram_clk = ClockSignal("sys2x_ps")
            else:
                pll.create_clkout(self.cd_sys_ps, sys_clk_freq, phase=90)
                sdram_clk = ClockSignal("sys_ps")
            self.specials += DDROutput(1, 0, platform.request("sdram_clock"), sdram_clk)

        # DDR3 clock
        if with_ddr3:
            self.specials += [
                Instance("DHCE",
                    i_CLKIN  = cd_ddr_i.clk,
                    i_CEN    = self.stop,
                    o_CLKOUT = cd_ddr.clk
                ),
                Instance("CLKDIV",
                    p_DIV_MODE = str(ddr3_nphases),
                    i_CALIB    = 0,
                    i_HCLKIN   = cd_ddr.clk,
                    i_RESETN   = ~self.reset,
                    o_CLKOUT   = self.cd_sys.clk
                ),
                AsyncResetSynchronizer(self.cd_sys, ~pll.locked | self.reset),
            ]
            # Keep init running while DHCE/CLKDIV are stopped or reset.
            # Launch stop on a fast-clock falling edge, leaving a full fast
            # cycle for DHCE's CEN setup. Keep the 50 MHz sequence duration.
            init_phase = 180*50e6/(ddr3_nphases*sys_clk_freq)
            pll.create_clkout(self.cd_init, 50e6, phase=init_phase)

        if with_video_pll:
            self.cd_hdmi   = ClockDomain()
            self.cd_hdmi5x = ClockDomain()
            pll.create_clkout(self.cd_hdmi5x, 125e6, margin=1e-3)
            self.specials += Instance("CLKDIV",
                p_DIV_MODE = "5",
                i_HCLKIN   = self.cd_hdmi5x.clk,
                i_RESETN   = 1, # Disable reset signal.
                i_CALIB    = 0, # No calibration.
                o_CLKOUT   = self.cd_hdmi.clk
            )
        if with_pcie:
            # Keep the vendor UPAR handshake logic near the fixed SERDES macro.
            platform.toolchain.options["serdesRetiming"] = 1
            self.pcie_pll = pcie_pll = GW5APLL(devicename=platform.devicename, device=platform.device, name="pcie_pll")
            if pcie_clk_freq == 100e6:
                # Match Gowin's 100 MHz PCIe example: VCO=800 MHz, ODIV=8.
                pcie_pll.vco_freq_range = (800e6, 800e6)
            pcie_pll.register_clkin(clk50, 50e6)
            pcie_pll.create_clkout(self.cd_crg_pcie, pcie_clk_freq, with_reset=False)
            pcie_clk = self.cd_crg_pcie.clk
            # Name it pcie_clk: the PHY's pcie domain (used by add_pcie's false paths) is a copy.
            pcie_config = pcie_pll.compute_config()
            platform.add_generated_clock_constraint(pcie_clk, clk50,
                multiply_by = pcie_config["fdiv"]*pcie_config["mdiv"],
                divide_by   = pcie_config["idiv"]*pcie_config["odiv0"],
                name        = "pcie_clk",
                pin         = "pcie_pll/CLKOUT0")
            sys_clk = self.cd_sys.clk
            if not with_ddr3:
                pll.add_generated_clock_constraints(platform)
            platform.add_false_path_constraints(sys_clk, pcie_clk)
            # Only the reset-request toggle crosses to the POR synchronizer.
            platform.toolchain.add_false_path_through(rst_toggle,
                from_clock=sys_clk, to_clock=clk50)

        if with_ddr3:
            # Preserve the PLL/CLKDIV relationship for timing analysis.
            config  = pll.compute_config()
            ddr_clk = pll.clkouts[0].clk
            platform.add_generated_clock_constraint(ddr_clk, clk50,
                multiply_by = config["fdiv"]*config["mdiv"],
                divide_by   = config["idiv"]*config["odiv0"],
                pin         = "PLL/CLKOUT0")
            platform.add_generated_clock_constraint(self.cd_sys.clk, ddr_clk,
                divide_by = ddr3_nphases)
            init_index = next(n for n, cd in pll.clkout_cds.items() if cd is self.cd_init)
            platform.add_generated_clock_constraint(self.cd_init.clk, clk50,
                multiply_by = config["fdiv"]*config["mdiv"],
                divide_by   = config["idiv"]*config[f"odiv{init_index}"],
                pin         = f"PLL/CLKOUT{init_index}",
                phase       = pll.clkouts[init_index].phase)

# BaseSoC ------------------------------------------------------------------------------------------

class BaseSoC(SoCCore):
    def __init__(self, sys_clk_freq=50e6,
        with_ethernet       = True,
        with_etherbone      = False,
        eth_phy             = "rgmii",
        eth_sfp             = 0,
        eth_ip              = "192.168.1.50",
        remote_ip           = "",
        eth_dynamic_ip      = False,
        with_video_terminal = False,
        with_hdmi_out_terminal  = False,
        with_hdmi_out_colorbars = False,
        with_ddr3           = True,
        ddr3_rate           = "1:2",
        with_sdram          = False,
        sdram_model         = "sipeed",
        sdram_rate          = "1:2",
        with_pcie           = False,
        with_pcie_epc       = False,
        pcie_csr            = None,
        pcie_clk_freq       = 125e6,
        pcie_phy_path       = None,
        pcie_cdc_pipelined  = False,
        pcie_soft           = False,
        with_led_chaser     = True,
        with_rgb_led        = False,
        with_fan_pwm        = True,
        with_buttons        = True,
        dock                = "standard",
        with_ae350_jtag     = False,
        with_ae350_leds     = False,
        with_ae350_buttons  = False,
        with_ae350_uart2    = False,
        with_spi_flash      = False,
        spi_flash_offset    = 0x000000,
        spi_flash_size      = 0xa00000,
        rom_boot_address    = None,
        **kwargs):
        assert ddr3_rate in ("1:2", "1:4")
        ddr3_nphases = int(ddr3_rate[-1])

        platform = sipeed_tang_mega_138k_pro.Platform(dock=dock, toolchain="gowin")
        if dock is None:
            with_buttons = False # Buttons/Fan are on the dock.
            with_fan_pwm = False

        ae350_gpio_pads = {}

        # Memory configuration ---------------------------------------------------------------------
        integrated_main_ram_size = kwargs.get("integrated_main_ram_size", 0)

        with_ddr3  = with_ddr3 and not (with_sdram or integrated_main_ram_size)
        with_sdram = with_sdram and not integrated_main_ram_size

        assert not with_sdram or (sdram_model in ["sipeed", "mister"])

        if with_sdram:
            platform.add_extension({
                "sipeed": sipeed_tang_mega_138k_pro.sipeedSDRAM(),
                "mister": sipeed_tang_mega_138k_pro.misterSDRAM()}[sdram_model]
            )

        # CRG --------------------------------------------------------------------------------------
        cpu_clk_freq = int(800e6) if kwargs["cpu_type"] == "gowin_ae350" else 0
        self.crg = _CRG(platform, sys_clk_freq, cpu_clk_freq,
            with_sdram     = with_sdram,
            with_ddr3      = with_ddr3,
            ddr3_rate      = ddr3_rate,
            with_video_pll = with_video_terminal or with_hdmi_out_terminal or with_hdmi_out_colorbars,
            with_pcie      = with_pcie or with_pcie_epc,
            pcie_clk_freq  = pcie_clk_freq,
        )
        # SoCCore ----------------------------------------------------------------------------------
        if with_ae350_uart2 and kwargs.get("uart_name", "serial") == "serial":
            kwargs["uart_name"] = "stub" # LiteX UART stays, but the serial pads go to the AE350 UART2.
        SoCCore.__init__(self, platform, sys_clk_freq, ident="LiteX SoC on Tang Mega 138K Pro", **kwargs)
        if cpu_clk_freq:
            self.add_config("CPU_CLK_FREQ", cpu_clk_freq)
        if rom_boot_address is not None:
            self.add_constant("ROM_BOOT_ADDRESS", rom_boot_address)

        # SPI Flash --------------------------------------------------------------------------------
        if with_spi_flash:
            from litespi import LiteSPI, LiteSPIPHY
            from litespi.opcodes import SpiNorFlashOpCodes as Codes
            from litespi.modules import W25Q128JV

            pads = platform.request("spiflash")
            self.comb += [pads.wp_n.eq(1), pads.hold_n.eq(1)]
            phy = LiteSPIPHY(pads, W25Q128JV(Codes.READ_1_1_1), device=platform.device, default_divisor=2, rate="1:1")
            self.spiflash = LiteSPI(phy, mmap_endianness=self.cpu.endianness, with_master=False)
            self.spiflash.add_module(name="phy", module=phy)
            self.add_constant("SPIFLASH_MODULE_NAME", "W25Q128JV")
            # XIP: map the CPU ROM window to the firmware offset in flash.
            self.bus.add_slave(name="spiflash", slave=self.spiflash.bus,
                region=SoCRegion(origin=self.cpu.mem_map["rom"], size=spi_flash_size, mode="rx", cached=True),
                dst_region=SoCRegion(origin=spi_flash_offset, size=spi_flash_size))
            # Add ROM linker region over the mapped flash window.
            if not self.integrated_rom_size:
                self.bus.add_region("rom", SoCRegion(
                    origin = self.bus.regions["spiflash"].origin,
                    size   = spi_flash_size,
                    mode   = "rx",
                    linker = True)
                )

        # DDR3 SDRAM -------------------------------------------------------------------------------
        if with_ddr3:
            # At CK <= 125 MHz, use DDR3 DLL-off mode (CL6/CWL6, no ODT).
            self.ddrphy = GW5DDRPHY(
                pads         = platform.request("ddram"),
                sys_clk_freq = sys_clk_freq,
                dll_off      = (ddr3_nphases*sys_clk_freq <= 125e6),
                nphases      = ddr3_nphases,
            )
            self.ddrphy.settings.rtt_nom = "disabled"
            self.comb += self.crg.stop.eq(self.ddrphy.init.stop)
            self.comb += self.crg.reset.eq(self.ddrphy.init.reset)
            # GW5DDRPHYInit asserts and releases reset while the DDR clock is
            # stopped, with eight init cycles on each side before it restarts.
            # Keep the stop/CEN and all ordinary DDR data paths timed.
            platform.toolchain.add_false_path_through(self.ddrphy.init.reset)
            self.add_sdram("sdram",
                phy           = self.ddrphy,
                module        = H5TQ4G63EFR(sys_clk_freq, ddr3_rate),
                l2_cache_size = kwargs.get("l2_size", 8192)
            )

        # Video ------------------------------------------------------------------------------------
        if with_video_terminal:
            hdmi_pads = platform.request("hdmi_in") # yes DVI_RX because DVI_TX seems not working
            self.comb += hdmi_pads.hdp.eq(1)
            self.videophy = VideoGowinHDMIPHY(hdmi_pads, clock_domain="hdmi")
            #self.add_video_colorbars(phy=self.videophy, timings="640x480@60Hz", clock_domain="hdmi")
            self.add_video_terminal(phy=self.videophy, timings="640x480@75Hz", clock_domain="hdmi")

        # HDMI Out ---------------------------------------------------------------------------------
        if with_hdmi_out_terminal or with_hdmi_out_colorbars:
            hdmi_out_pads = platform.request("hdmi_out")
            self.comb += hdmi_out_pads.hdp.eq(1)
            self.hdmi_out_phy = VideoGowinHDMIPHY(hdmi_out_pads, clock_domain="hdmi")
            if with_hdmi_out_terminal:
                self.add_video_terminal(phy=self.hdmi_out_phy, timings="640x480@60Hz", clock_domain="hdmi")
            if with_hdmi_out_colorbars:
                self.add_video_colorbars(phy=self.hdmi_out_phy, timings="640x480@60Hz", clock_domain="hdmi")

        # Same mapping as the Gowin ae350_demo reference design: GPIO[2:0] = LED1..3, GPIO[5:3] = S0..S2.
        if with_ae350_leds:
            ae350_gpio_pads.update({i: platform.request("led_n", i + 1) for i in range(0, 3)})

        if with_ae350_buttons:
            ae350_gpio_pads.update({3 + i: platform.request("btn_n", i) for i in range(0, 3)})

        if ae350_gpio_pads:
            self.cpu.connect_gpio(ae350_gpio_pads)

        # Leds -------------------------------------------------------------------------------------
        if with_led_chaser:
            self.leds = LedChaser(
                pads         = platform.request_remaining("led_n"), # Whatever the AE350 GPIO did not take.
                sys_clk_freq = sys_clk_freq
            )

        # Buttons ---------------------------------------------------------------------------------
        if with_buttons:
            self.buttons = GPIOIn(Cat(platform.request_remaining("btn_n"))) # Whatever the AE350 GPIO did not take.

        # WS2812 -----------------------------------------------------------------------------------
        if with_rgb_led:
            self.ws2812 = WS2812(platform.request("led_ws2812"), nleds=1, sys_clk_freq=sys_clk_freq)
            self.bus.add_slave(name="ws2812", slave=self.ws2812.bus, region=SoCRegion(
                origin = 0x2000_0000,
                size   = 4,
            ))

        # Fan --------------------------------------------------------------------------------------
        if with_fan_pwm:
            self.fan = PWM(
                pwm            = platform.request("fan").pwm,
                with_csr       = True,
                default_enable = 1,
                default_width  = 1000,
                default_period = 2000,
            )

        # Ethernet / Etherbone ---------------------------------------------------------------------
        if with_ethernet or with_etherbone:
            if eth_phy == "rgmii":
                self.ethphy = LiteEthPHYRGMII(
                    clock_pads = self.platform.request("eth_clocks"),
                    pads       = self.platform.request("eth"),
                    tx_delay   = 2e-9,
                    rx_delay   = 2e-9)
                clk50_half = Signal()
                self.specials += Instance("CLKDIV",
                    p_DIV_MODE = "2",
                    i_HCLKIN   = platform.lookup_request("clk50"),
                    i_RESETN   = 1,
                    i_CALIB    = 0,
                    o_CLKOUT   = clk50_half)
                self.specials += DDROutput(1, 0, platform.request("ephy_clk"), clk50_half)
            elif eth_phy == "1000basex":
                if with_pcie:
                    raise ValueError("1000BASE-X and PCIe require a combined SerDes configuration.")
                from liteeth.phy.gw5_1000basex import GW5_1000BASEX
                sfp_pads = platform.request("sfp", eth_sfp)
                self.comb += sfp_pads.tx_disable.eq(0)
                self.ethphy = GW5_1000BASEX(platform, lane=eth_sfp)
            elif eth_phy == "10gbaser":
                if with_pcie:
                    raise ValueError("10GBASE-R and PCIe require a combined SerDes configuration.")
                from liteeth.phy import GW5_10G_BASER
                sfp_pads = platform.request("sfp", eth_sfp)
                self.comb += sfp_pads.tx_disable.eq(0)
                self.ethphy = GW5_10G_BASER(platform, lane=eth_sfp)
            else:
                raise ValueError(f"Unsupported Ethernet PHY: {eth_phy}")
            if with_etherbone:
                self.add_etherbone(phy=self.ethphy, ip_address=eth_ip, with_ethmac=with_ethernet, data_width=32)
            if with_ethernet:
                self.add_ethernet(phy=self.ethphy, dynamic_ip=eth_dynamic_ip, local_ip=eth_ip, remote_ip=remote_ip, data_width=32)

        # SDR SDRAM --------------------------------------------------------------------------------
        if with_sdram:
            module_cls = {
                "sipeed": W9825G6KH6,
                "mister": AS4C32M16}[sdram_model]
            if sdram_rate == "1:2":
                sdrphy_cls = HalfRateGENSDRPHY
            else:
                sdrphy_cls = GENSDRPHY
            self.sdrphy = sdrphy_cls(platform.request("sdram"), sys_clk_freq)
            self.add_sdram("sdram",
                phy           = self.sdrphy,
                module        = module_cls(sys_clk_freq, sdram_rate),
                l2_cache_size = kwargs.get("l2_size", 8192)
            )

        # PCIe -------------------------------------------------------------------------------------
        if with_pcie and with_pcie_epc:
            raise ValueError("Select either --with-pcie or --with-pcie-epc.")
        if pcie_csr is not None:
            import os
            platform.toolchain.additional_tcl_commands.append(
                "set_csr {" + os.path.abspath(pcie_csr) + "}")
        if (with_pcie or with_pcie_epc) and pcie_soft:
            # LitePCIe soft PHY: Gen1 x1 on the GTR12 Q0 lane 0, "pcie_link" on the PCIe PLL clock.
            from litepcie.phy.soft import SoftPCIEPHY
            from litepcie.phy.soft.serdes.gtr12_gw5a import GW5APCIeSerDes
            pcie_pads = platform.request("pcie")
            # Upper CSR location: the CSR map of the other cores is the one of the hard IP designs.
            self.csr.add("pcie_serdes", n=16, use_loc_if_exists=True)
            self.pcie_serdes = GW5APCIeSerDes(platform, pcie_pads,
                link_cd   = self.crg.cd_crg_pcie,
                link_freq = pcie_clk_freq)
            self.pcie_phy = SoftPCIEPHY(platform, pcie_pads, serdes=self.pcie_serdes,
                data_width = 64,
                link_freq  = pcie_clk_freq,
                vendor_id  = 0x22c2, # IDs of the hard IP configuration (host drivers/tests).
                device_id  = 0x1100,
                # EPC: header, INTx, capabilities and MSI-X (8 vectors) set by the firmware.
                programmable_config = with_pcie_epc,
                msix_vectors        = 8 if with_pcie_epc else 0)
            self.pcie_phy.add_timing_constraints(self.crg.cd_sys.clk)
            self.pcie_phy.add_debug(enable_reset=1) # LTSSM enabled at start-up.
            self.pcie_phy.add_ltssm_tracer()
        elif with_pcie or with_pcie_epc:
            pcie_phy_kwargs = {}
            if pcie_phy_path is not None:
                pcie_phy_kwargs.update(ip_path=pcie_phy_path, with_config=pcie_csr is None)
            if pcie_cdc_pipelined:
                # Q0's hard PCIe block is on the top edge; keep its TLP PLL nearby.
                platform.add_platform_command('INS_LOC "pcie_pll" PLL_L[0]')
                pcie_phy_kwargs.update(cdc_with_bram=False, cdc_depth=4,
                    cdc_pipelined=True, rx_timing_buffers=True)
            self.pcie_phy = GW5APCIEPHY(platform, platform.request("pcie"), nlanes=4, cd="sys",
                **pcie_phy_kwargs)
        if with_pcie_epc:
            from litepcie.frontend.epc import LitePCIeEPC
            self.pcie_epc = LitePCIeEPC(self.pcie_phy)
            self.bus.add_master(name="pcie_epc", master=self.pcie_epc.bus)
            # Window of the CPU on the memory of the host, in the IO region.
            self.bus.add_slave(name="pcie_outbound", slave=self.pcie_epc.outbound_bus, region=SoCRegion(
                origin = self.mem_map.get("pcie_outbound", 0xe900_0000),
                size   = self.pcie_epc.outbound_size,
                cached = False))
            if self.irq.enabled:
                self.irq.add("pcie_epc", use_loc_if_exists=True)
        if with_pcie:
            self.add_pcie(phy=self.pcie_phy, ndmas=1, data_width=64 if pcie_soft else 256,
                dma_table_buffered=True)

        # AE350 JTAG -------------------------------------------------------------------------------
        if with_ae350_jtag:
            if with_sdram:
                raise ValueError("AE350 JTAG and SDR SDRAM share pins on J23 and cannot be enabled together.")
            self.cpu.connect_jtag(platform.request("ae350_jtag"))

        # AE350 UART2
        if with_ae350_uart2:
            self.cpu.connect_uart(2, platform.request("serial"))

# Build --------------------------------------------------------------------------------------------

def main():
    from litex.build.parser import LiteXArgumentParser
    parser = LiteXArgumentParser(platform=sipeed_tang_mega_138k_pro.Platform, description="LiteX SoC on Tang Mega 138K Pro.")
    parser.add_target_argument("--flash",               action="store_true",      help="Flash bitstream.")
    parser.add_target_argument("--prog-kit",            default="openfpgaloader", help="Programmer select from Gowin/openFPGALoader.")
    parser.add_target_argument("--sys-clk-freq",        default=50e6, type=float, help="System clock frequency.")
    parser.add_target_argument("--dock",                default="standard",       choices=[*sipeed_tang_mega_138k_pro.docks, "none"], help="Dock (standard or none for SoM only).")
    parser.add_target_argument("--with-sdram",          action="store_true",      help="Use the optional SDRAM module instead of DDR3.")
    parser.add_target_argument("--sdram-model",         default="sipeed",
        choices=[
            "sipeed",
            "mister"
    ], help="SDRAM module model.")
    parser.add_target_argument("--without-ddr3",        action="store_true",      help="Disable DDR3 SDRAM.")
    parser.add_target_argument("--ddr3-rate",           default="1:2", choices=["1:2", "1:4"],
        help="DDR3 PHY clock ratio. For 1:4, use --sys-clk-freq=25e6 (DLL-off) or 100e6 (DLL-on).")
    parser.add_target_argument("--with-video-terminal", action="store_true",     help="Enable Video Terminal (HDMI).")
    parser.add_target_argument("--with-hdmi-out-terminal",  action="store_true", help="Enable HDMI Out Video Terminal.")
    parser.add_target_argument("--with-hdmi-out-colorbars", action="store_true", help="Enable HDMI Out Video Colorbars.")
    ethopts = parser.target_group.add_mutually_exclusive_group()
    ethopts.add_argument("--with-ethernet",  action="store_true", help="Enable Ethernet support.")
    ethopts.add_argument("--with-etherbone", action="store_true", help="Enable Etherbone support.")
    parser.add_target_argument("--eth-phy", default="rgmii", choices=["rgmii", "1000basex", "10gbaser"],
        help="Ethernet PHY: RGMII, 1000BASE-X on SFP (100 MHz REFCLK1) or 10GBASE-R on SFP (125 MHz REFCLK0).")
    parser.add_target_argument("--eth-sfp", default=0, type=int, choices=[0, 1], help="Ethernet SFP.")
    parser.add_target_argument("--eth-dynamic-ip", action="store_true",     help="Enable dynamic Ethernet IP assignment.")
    parser.add_target_argument("--remote-ip",      default="192.168.1.100", help="Remote IP address of TFTP server.")
    parser.add_target_argument("--eth-ip", "--local-ip", dest="eth_ip", default="192.168.1.50", help="Ethernet/Etherbone IP address.")
    parser.add_target_argument("--pcie-clk-freq", default=125e6, type=float, help="PCIe TLP clock frequency; must match the generated IP.")
    parser.add_target_argument("--pcie-csr", default=None, help="Gowin SERDES configuration file matching the PCIe IP (.csr).")
    parser.add_target_argument("--with-pcie-epc", action="store_true",      help="Enable firmware-controlled PCIe endpoint BAR0.")
    parser.add_target_argument("--with-pcie",      action="store_true",     help="Enable PCIe support.")
    parser.add_target_argument("--pcie-phy-path", default=None, help="Directory of a generated Gowin PCIe PHY IP.")
    parser.add_target_argument("--pcie-cdc-pipelined", action="store_true", help="Enable banked CDC writes, TX/RX timing buffers and Q0-side PLL placement.")
    parser.add_target_argument("--pcie-soft", action="store_true", help="Use the LitePCIe soft PHY (Gen1 x1 on the GTR12) instead of the hard PCIe IP.")
    parser.add_target_argument("--with-rgb-led",   action="store_true",     help="Enable WS2812 RGB Led.")
    parser.add_target_argument("--without-fan",    action="store_true",     help="Disable Fan PWM.")
    parser.add_target_argument("--without-leds",   action="store_true",     help="Disable LED Chaser.")
    parser.add_target_argument("--without-buttons", action="store_true",    help="Disable Buttons.")
    parser.add_target_argument("--with-ae350-jtag", action="store_true",    help="Enable AE350 JTAG.")
    parser.add_target_argument("--with-ae350-leds", action="store_true",    help="Use LED1..3 by AE350 GPIO[2:0]).")
    parser.add_target_argument("--with-ae350-buttons", action="store_true", help="Use Button S0..S2 by AE350 GPIO[5:3]).")
    parser.add_target_argument("--with-ae350-uart2",  action="store_true",  help="Use serial pads by AE350 UART2.")
    parser.add_target_argument("--with-spi-flash",  action="store_true",    help="Enable SPI flash.")
    parser.add_target_argument("--spi-flash-offset", default=0x000000, type=lambda x: int(x, 0), help="Flash offset mapped at 0x80000000.")
    parser.add_target_argument("--spi-flash-size",   default=0xa00000, type=lambda x: int(x, 0), help="Size of the SPI flash window.")
    parser.add_target_argument("--rom-boot-address", default=None, type=lambda x: int(x, 0),
        help="Application CPU address for the BIOS ROM boot method.")
    args = parser.parse_args()

    assert not (args.with_etherbone and args.eth_dynamic_ip)

    soc = BaseSoC(
        sys_clk_freq        = args.sys_clk_freq,
        dock                = None if args.dock == "none" else args.dock,
        with_video_terminal = args.with_video_terminal,
        with_hdmi_out_terminal  = args.with_hdmi_out_terminal,
        with_hdmi_out_colorbars = args.with_hdmi_out_colorbars,
        with_ddr3           = not args.without_ddr3,
        ddr3_rate           = args.ddr3_rate,
        with_sdram          = args.with_sdram,
        sdram_model         = args.sdram_model,
        with_pcie           = args.with_pcie,
        with_pcie_epc       = args.with_pcie_epc,
        pcie_csr            = args.pcie_csr,
        pcie_clk_freq       = args.pcie_clk_freq,
        pcie_phy_path       = args.pcie_phy_path,
        pcie_cdc_pipelined  = args.pcie_cdc_pipelined,
        pcie_soft           = args.pcie_soft,
        with_rgb_led        = args.with_rgb_led,
        with_fan_pwm        = not args.without_fan,
        with_led_chaser     = not args.without_leds,
        with_buttons        = not args.without_buttons,
        with_ethernet       = args.with_ethernet,
        with_etherbone      = args.with_etherbone,
        eth_phy             = args.eth_phy,
        eth_sfp             = args.eth_sfp,
        eth_ip              = args.eth_ip,
        remote_ip           = args.remote_ip,
        eth_dynamic_ip      = args.eth_dynamic_ip,
        with_ae350_jtag     = args.with_ae350_jtag,
        with_ae350_leds     = args.with_ae350_leds,
        with_ae350_buttons  = args.with_ae350_buttons,
        with_ae350_uart2    = args.with_ae350_uart2,
        with_spi_flash      = args.with_spi_flash,
        spi_flash_offset    = args.spi_flash_offset,
        spi_flash_size      = args.spi_flash_size,
        rom_boot_address    = args.rom_boot_address,
        **parser.soc_argdict
    )

    builder = Builder(soc, **parser.builder_argdict)
    if args.build:
        builder.build(**parser.toolchain_argdict)

    if args.load:
        prog = soc.platform.create_programmer(kit=args.prog_kit)
        prog.load_bitstream(builder.get_bitstream_filename(mode="sram"))

    if args.flash:
        prog = soc.platform.create_programmer(kit=args.prog_kit)
        prog.flash(0, builder.get_bitstream_filename(mode="flash", ext=".fs"), external=True)

if __name__ == "__main__":
    main()
