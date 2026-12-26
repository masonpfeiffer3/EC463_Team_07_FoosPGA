# =============================================================================
#  goalie_pcb.xdc  --  KV260 Pmod J2 -> breakout PCB J1 (interfaces.md §2.1)
# =============================================================================
#  Port names: rename the external ports in the block design to these (Make
#  External adds a _0 suffix), or edit the names below.
#
#  Package pins are the Kria-PYNQ base.xdc pmod[7:0] bus. Pins 7-10 follow
#  the same mapping that already worked for the MT6701 encoder test (ikwzm
#  Kv260-Pmod XDC); interfaces.md §15 still lists it as "confirm at first
#  plug-in", so check SCLK / STROBE on a scope before connecting the drive.
#
#   Signal         Pmod  KV260 label  Package
#   pmod_sclk       1     J2.1         H12
#   pmod_sdo        2     J2.3         E10
#   pmod_sdi        3     J2.5         D10
#   pmod_strobe     4     J2.7         C11
#   pmod_out_en     7     J2.2         B10
#   pmod_enc_clk    8     J2.4         E12
#   pmod_enc_mosi   9     J2.6         D11
#   pmod_enc_miso  10     J2.8         B11
# =============================================================================

set_property PACKAGE_PIN H12 [get_ports pmod_sclk]
set_property PACKAGE_PIN E10 [get_ports pmod_sdo]
set_property PACKAGE_PIN D10 [get_ports pmod_sdi]
set_property PACKAGE_PIN C11 [get_ports pmod_strobe]
set_property PACKAGE_PIN B10 [get_ports pmod_out_en]
set_property PACKAGE_PIN E12 [get_ports pmod_enc_clk]
set_property PACKAGE_PIN D11 [get_ports pmod_enc_mosi]
set_property PACKAGE_PIN B11 [get_ports pmod_enc_miso]

set_property IOSTANDARD LVCMOS33 [get_ports {pmod_sclk pmod_sdo pmod_sdi pmod_strobe pmod_out_en pmod_enc_clk pmod_enc_mosi pmod_enc_miso}]

# 20 MHz edges over a <= 150 mm cable with 33 ohm series resistors on the PCB:
# moderate drive, fast slew on SCLK/SDO only.
set_property DRIVE 8 [get_ports {pmod_sclk pmod_sdo pmod_strobe pmod_out_en pmod_enc_clk pmod_enc_mosi}]
set_property SLEW FAST [get_ports {pmod_sclk pmod_sdo}]
set_property SLEW SLOW [get_ports {pmod_strobe pmod_out_en pmod_enc_clk pmod_enc_mosi}]

# ---- I/O timing --------------------------------------------------------------
# All Pmod outputs come straight from 200 MHz flip-flops. The PCB samples SDO
# on SCLK edges that we generate ourselves, half a bit (25 ns) after SDO
# changes, so board-level timing has ~25 ns of margin by construction.
# SDI's arrival time is unknown and is calibrated at run time by SDI_PHASE,
# so a static input constraint would be meaningless.
set_false_path -to   [get_ports {pmod_sclk pmod_sdo pmod_strobe pmod_out_en pmod_enc_clk pmod_enc_mosi}]
set_false_path -from [get_ports {pmod_sdi pmod_enc_miso}]

# ---- clock-domain crossings (pl_clk0 100 MHz <-> pl_clk1 200 MHz) -----------
# Every crossing is synchronised in the RTL:
#   100 -> 200: out_word, sdi_phase, test bit through 2-FF ASYNC_REG chains
#   200 -> 100: frame_toggle / out_en through 3-FF / 2-FF chains; the 32-bit
#               input word is copied only after the toggle arrives, when it
#               has been stable for >= 3 clocks and stays stable for a frame.
# So the timing tool must not analyse these paths as if they were
# synchronous. The Zynq MPSoC block design names its PL clocks clk_pl_0 and
# clk_pl_1 (check with report_clocks if yours differ).
set_clock_groups -asynchronous -group [get_clocks clk_pl_0] -group [get_clocks clk_pl_1]
