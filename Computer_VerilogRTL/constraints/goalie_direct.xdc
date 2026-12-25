# =============================================================================
#  goalie_direct.xdc  --  BACKUP build: drive + switches straight on Pmod J2
#  (goalie_direct_axi.v, BACKUP_DIRECT.md). Use INSTEAD of goalie_pcb.xdc,
#  never both: they put different signals on the same 8 package pins.
# =============================================================================
#   Pmod  KV260 J2  Package  Port            Direction
#   1     J2.1      H12      pmod_step_n     out  -> BSS138 LV1
#   2     J2.3      E10      pmod_dir_n      out  -> BSS138 LV2
#   3     J2.5      D10      pmod_srv_on     out  -> 1k -> Q1 base (DI1)
#   4     J2.7      C11      pmod_alm_clr    out  -> 1k -> Q2 base (DI2)
#   7     J2.2      B10      pmod_do1_n      in   <- drive DO+ (DO- to GND)
#   8     J2.4      E12      pmod_estop_n    in   <- E-stop NC contact to GND
#   9     J2.6      D11      pmod_home_n     in   <- home switch NC to GND
#   10    J2.8      B11      pmod_lim_n      in   <- limit switch NC to GND
#   VCC 3.3 V: J2.11 / J2.12     GND: J2.9 / J2.10   (Pmod pins 6/12, 5/11)
#
#  Pins 1, 2, 4, 7 were confirmed with the logic analyser (bench test
#  2026-11-16). Pins 8-10 follow the same ikwzm/Kria-PYNQ mapping as the
#  MT6701 encoder test; check them with 'goalie_bringup.py inputs'.
# =============================================================================

set_property PACKAGE_PIN H12 [get_ports pmod_step_n]
set_property PACKAGE_PIN E10 [get_ports pmod_dir_n]
set_property PACKAGE_PIN D10 [get_ports pmod_srv_on]
set_property PACKAGE_PIN C11 [get_ports pmod_alm_clr]
set_property PACKAGE_PIN B10 [get_ports pmod_do1_n]
set_property PACKAGE_PIN E12 [get_ports pmod_estop_n]
set_property PACKAGE_PIN D11 [get_ports pmod_home_n]
set_property PACKAGE_PIN B11 [get_ports pmod_lim_n]

set_property IOSTANDARD LVCMOS33 [get_ports {pmod_step_n pmod_dir_n pmod_srv_on pmod_alm_clr pmod_do1_n pmod_estop_n pmod_home_n pmod_lim_n}]

# 12 mA for the BSS138 LV side and the transistor bases (the Pico test used
# 12 mA too). Slow edges: the fastest signal is a 4 us STEP pulse.
set_property DRIVE 12 [get_ports {pmod_step_n pmod_dir_n pmod_srv_on pmod_alm_clr}]
set_property SLEW SLOW [get_ports {pmod_step_n pmod_dir_n pmod_srv_on pmod_alm_clr}]

# Weak internal pull-ups keep an unconnected input at its SAFE level (open).
# They are only ~10-50 k: still fit the external 10 k pull-ups to 3.3 V.
set_property PULLUP TRUE [get_ports {pmod_do1_n pmod_estop_n pmod_home_n pmod_lim_n}]

# Asynchronous pins: outputs come from flip-flops, inputs go through a 2-FF
# synchroniser in the RTL. No board-level timing to analyse.
set_false_path -to   [get_ports {pmod_step_n pmod_dir_n pmod_srv_on pmod_alm_clr}]
set_false_path -from [get_ports {pmod_do1_n pmod_estop_n pmod_home_n pmod_lim_n}]
