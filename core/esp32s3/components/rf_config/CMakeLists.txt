include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/2glora_sources.cmake")

idf_component_register(
    INCLUDE_DIRS "${ESPDR_FIRMWARE}/packet" "${ESPDR_FIRMWARE}/src" "${ESPDR_FIRMWARE}/protocol" "${2GLORA_MODEM}"
                 "${2GLORA_ROOT}/core/dsp")

# The feature set of the validated regression RAM image (firmware/README.md: make
# NARROWBAND=1 LORA=1 OWN_OPT=-O2 DEC_N=4 DECIM_CORE0=1). DEC_N=4 selects the lean CIC4 first stage of
# s3_dsp/decim.h, ESPDR_DECIM_CORE0=1 the layout "one decimator on core 0" (patches 0003/0004).
if(GLORA_STANDARD_PHY)
    math(EXPR GLORA_RING_BYTES "2 * ${GLORA_RING_CHIPS}")
else()
    math(EXPR GLORA_RING_BYTES "4 * ${GLORA_RING_CHIPS}")
endif()
if(GLORA_NO_RAW_USB)
    target_compile_definitions(${COMPONENT_LIB} INTERFACE ESPDR_COMPACT_FIFO=1)
elseif(GLORA_RING_BYTES LESS 16128)
    set(GLORA_RING_BYTES 16128)
endif()
target_compile_definitions(${COMPONENT_LIB} INTERFACE
    ESPDR_NARROWBAND=1 ESPDR_LORA=1
    LORA_ESP32=1 LORA_SF=${GLORA_SF} LORA_DEM_RING_CHIPS=${GLORA_RING_CHIPS}u
    LORA_DEM_RING_RAM_BYTES=${GLORA_RING_BYTES}u LORA_UNIT_BUDGET_CYCLES=180000u
    DEC_N=4 ESPDR_DECIM_CORE0=1)
if(GLORA_SPECTRAL_RX)
    target_compile_definitions(${COMPONENT_LIB} INTERFACE LORA_RX_SPLIT=1 LORA_SPECTRAL_RX=1 LORA_RX_PRECISION=1 LORA_WIDE_INPUT_DIV3=1)
    if(GLORA_RUNTIME_SF AND GLORA_STANDARD_PHY AND GLORA_FFT_AES3)
        target_compile_definitions(${COMPONENT_LIB} INTERFACE LORA_RUNTIME_SF=1)
    endif()
endif()
if(GLORA_STANDARD_PHY)
    target_compile_definitions(${COMPONENT_LIB} INTERFACE ESPDR_STANDARD_PHY=1 ESPDR_RX_MEDIUM_RING=1
        LORA_DEM_SPLIT_HISTORY=1 LORA_PUMP_SLICE_CYCLES=1u)
endif()
if(GLORA_SF EQUAL 8)
    # Leave room for a 256-point window before the next bank switch.
    target_compile_definitions(${COMPONENT_LIB} INTERFACE LORA_PUMP_STEP_CYCLES=96000u)
endif()
# 2glora experiment: the Wi-Fi AGC of the PHY stays on (docs/AGC_2026-12-12.md).
if(GLORA_RX_THREE_BANKS)
    target_compile_definitions(${COMPONENT_LIB} INTERFACE ESPDR_RX_THREE_BANKS=1)
endif()
if(GLORA_RX_UNMASK)
    target_compile_definitions(${COMPONENT_LIB} INTERFACE ESPDR_RX_UNMASK=1)
endif()
if(GLORA_TX)
    target_compile_definitions(${COMPONENT_LIB} INTERFACE ESPDR_TX=1)
    if(GLORA_TX_GPTIMER)
        target_compile_definitions(${COMPONENT_LIB} INTERFACE ESPDR_TX_GPTIMER=1)
    elseif(GLORA_NO_RAW_USB)
        target_compile_definitions(${COMPONENT_LIB} INTERFACE ESPDR_TX_CORE1=1)
    else()
        target_compile_definitions(${COMPONENT_LIB} INTERFACE ESPDR_TX_CORE1=1 ESPDR_RAW_TX=1)
    endif()
endif()
if(DEFINED GLORA_RX_BANKS AND NOT GLORA_RX_BANKS MATCHES "^(|2|3)$")
    message(FATAL_ERROR "GLORA_RX_BANKS must be 2 or 3")
endif()
if(GLORA_RX_BANKS STREQUAL "3" AND NOT GLORA_RX_THREE_BANKS)
    message(FATAL_ERROR "Three-bank RX requires the ROM-safe capture path")
endif()
if(GLORA_RX_BANKS STREQUAL "2")
    if(NOT GLORA_STANDARD_PHY OR NOT GLORA_SPECTRAL_RX OR NOT GLORA_RUNTIME_SF OR NOT GLORA_FFT_AES3)
        message(FATAL_ERROR "Two-bank RX requires standard runtime spectral PHY without raw test/probe overlays")
    endif()
    target_compile_definitions(${COMPONENT_LIB} INTERFACE ESPDR_RX_HEAP=1 LORA_RX_CFO_BRANCH=1)
endif()

if(GLORA_AIR14)
    target_compile_definitions(${COMPONENT_LIB} INTERFACE GLORA_AIR14=1)
    target_include_directories(${COMPONENT_LIB} INTERFACE "${ESPDR_FIRMWARE}/air14")
endif()
