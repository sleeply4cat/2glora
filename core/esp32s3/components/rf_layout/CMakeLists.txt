# The four ADC capture banks against the ESP-IDF heap, and the guards that the rest of the
# image stays out of them. See docs/SDK_PORT_2026-12-09.md, sections 4 and 11.

include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/2glora_sources.cmake")

# LDFRAGMENTS: what goes to RAM and what to flash.
idf_component_register(SRCS rf_layout.c PRIV_REQUIRES rf_config heap
    LDFRAGMENTS "${CMAKE_CURRENT_LIST_DIR}/linker.lf")

# Stops the link if code or static data reach the banks, or if the reservation went missing.
target_link_options(${COMPONENT_LIB} INTERFACE "-T${CMAKE_CURRENT_LIST_DIR}/ld/sram_guard.ld")
