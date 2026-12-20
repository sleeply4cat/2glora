include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/2glora_sources.cmake")

idf_component_register(SRCS "${ESPDR_FIRMWARE}/src/libc.c")

set_source_files_properties("${ESPDR_FIRMWARE}/src/libc.c" PROPERTIES COMPILE_OPTIONS
    "-Os;-ffreestanding;${2GLORA_CFLAGS};${2GLORA_LIBC_RENAMES}")
