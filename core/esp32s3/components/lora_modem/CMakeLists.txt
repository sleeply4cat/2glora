# Our LoRa modem (modem_c/lora), included directly. The demodulator paths run during a capture
# and go to RAM, the self-test, synthesiser and encoder (LORA_IDLE_CODE) go to flash: see
# ../rf_layout/linker.lf.

include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/2glora_sources.cmake")

set(LORA_MODEM_SOURCES lora_agc.c lora_dsp.c lora_demod.c lora_enc.c lora_phy.c lora_selftest.c lora_synth.c)
list(TRANSFORM LORA_MODEM_SOURCES PREPEND "${2GLORA_MODEM}/")

if(GLORA_FFT_AES3)
    list(APPEND LORA_MODEM_SOURCES lora_fft128_aes3.S lora_dechirp_s3.S)
endif()
idf_component_register(SRCS ${LORA_MODEM_SOURCES} PRIV_REQUIRES rf_config espdr_libc)

# OWN_OPT=-O2: the level of the validated regression RAM image (firmware/README.md), not the
# Makefile's default. On the bench, -Os under GCC 14.2 pushed the longest pump step to 80 085
# cycles against the 48 000 bound (LORA_PUMP_STEP_CYCLES) and the capture failed with
# ESP_FAIL_START; at -O2 the RAM image measures 41 725.
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 ${2GLORA_CFLAGS} ${2GLORA_LIBC_RENAMES})

if(GLORA_FFT_AES3)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE LORA_FFT_FIXED=2 LORA_FFT_AES3=1 LORA_DECHIRP_S3=1)
endif()

if(GLORA_RX_BANKS STREQUAL "2")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE LORA_RX_Q15=1)
endif()
