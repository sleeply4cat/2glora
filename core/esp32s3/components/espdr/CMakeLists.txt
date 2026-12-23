include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/2glora_sources.cmake")

set(ESPDR_SRC "${ESPDR_FIRMWARE}/src")
set(ESPDR_SOURCES "${ESPDR_SRC}/boot.c" "${ESPDR_SRC}/radio.c" "${ESPDR_SRC}/capture.c"
                  "${ESPDR_SRC}/stream.c" "${ESPDR_SRC}/dsp.c")

if(GLORA_PACKET_RADIO)
    set(packet_sources packet/iq_frame.c packet/s3_radio.c)
endif()

list(APPEND ESPDR_SOURCES air14/air14.c)
if(MC_ROLE)
    list(APPEND ESPDR_SOURCES "${2GLORA_MODEM}/freqcal.c")
    set_source_files_properties("${2GLORA_MODEM}/freqcal.c" PROPERTIES COMPILE_OPTIONS "-O3")
endif()

idf_component_register(
    SRCS ${ESPDR_SOURCES} ${packet_sources} port/sdk_platform.c port/capture_run_mask.c port/core1_entry.S
         port/rfsdk_diag.c port/rfsdk_agc.c air14/air14_s3.S
    PRIV_REQUIRES esp_mm rf_config espdr_libc lora_modem esp_phy esp_timer esp_driver_gptimer heap)

# What firmware/Makefile gives every application source: -O3; dsp.o stays there, radio.o,
# boot.o, capture.o and stream.o get -Os appended (it comes last, so it wins).
# radio.c carries a stub esp_timer_get_time() for libphy, as in the RAM image; ESP-IDF has the
# real one, so the stub is renamed (unused, --gc-sections removes it).
set(ESPDR_AT_OS "${ESPDR_SRC}/boot.c" "${ESPDR_SRC}/radio.c" "${ESPDR_SRC}/capture.c" "${ESPDR_SRC}/stream.c")
set_source_files_properties(${ESPDR_SOURCES} PROPERTIES
    COMPILE_OPTIONS "-O3;-ffreestanding;${2GLORA_CFLAGS};${2GLORA_LIBC_RENAMES};-Desp_timer_get_time=espdr_esp_timer_get_time")
set_property(SOURCE ${ESPDR_AT_OS} APPEND PROPERTY COMPILE_OPTIONS "-Os")

# The SDK command interpreter is not part of the packet radio.
if(NOT GLORA_PACKET_RADIO)
    set_source_files_properties("${ESPDR_SRC}/boot.c" PROPERTIES COMPILE_DEFINITIONS ESPDR_SDK_COMMANDS)
endif()

# capture_run() runs with the interrupts of core 0 masked: see port/capture_run_mask.c.
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=capture_run")
# The diagnostics operations of the SDK image answer before the vendor's radio_set():
# see port/rfsdk_diag.c.
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=radio_set")

set_source_files_properties(air14/air14.c PROPERTIES COMPILE_OPTIONS "-O3;-fno-math-errno")

target_compile_definitions(${COMPONENT_LIB} PRIVATE AIR14_S3_ASM=1)
