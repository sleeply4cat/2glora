# The decimator's second copy, for core 1 (firmware/Makefile builds it as dsp_core1.o): core 1
# runs it from RAM next to its capture loop, with the tap tables left to the first copy.
# port/dsp_core1.c includes the vendor's src/dsp.c unmodified under the macros of the Makefile.

include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/2glora_sources.cmake")

idf_component_register(SRCS port/dsp_core1.c PRIV_REQUIRES rf_config)

set_source_files_properties(port/dsp_core1.c PROPERTIES COMPILE_OPTIONS "-O3;${2GLORA_CFLAGS}")
