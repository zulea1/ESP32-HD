PC test of the J1850 ECM map backup/restore (src/vpw/modules/ecm/vpw_ecm_map_core.*) against an ECM simulator that
follows the J1850 map spec. Every frame goes through the real pulse encoder and edge decoder (vpw_longframe.h)
with +-12 us edge jitter and random <8 us glitches. Maps are synthetic (valid header + checksum) for EcuVersion
B0/9F (6 KB) and 2C/CA (8 KB).

  cd tools/host_test_vpw_map
  g++ -std=c++17 -O1 -I. -I../../src/vpw/driver -I../../src/vpw/modules/ecm test_vpw_map.cpp \
      ../../src/vpw/modules/ecm/vpw_ecm_map_core.cpp ../../src/vpw/modules/ecm/vpw_ecm_algo.cpp -o t && ./t
