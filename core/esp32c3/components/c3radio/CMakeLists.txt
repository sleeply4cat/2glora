set(phy "${CMAKE_CURRENT_LIST_DIR}/../../../lora")
if(MC_ROLE)
    set(clock_source "${phy}/freqcal.c")
endif()
idf_component_register(SRCS ${clock_source} "irq.c" "radio.c" "receive.cpp" "${phy}/lora_phy.c" "${phy}/lora_enc.c"
    INCLUDE_DIRS "." "${phy}"
    PRIV_REQUIRES esp_phy esp_timer heap)
target_compile_definitions(${COMPONENT_LIB} PRIVATE GLORA_PACKET_RADIO=1)
target_compile_options(${COMPONENT_LIB} PRIVATE -O3)
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=_global_interrupt_handler" "-Wl,--script=${CMAKE_CURRENT_LIST_DIR}/banks.ld")
