# Paths and compile flags shared by the components of this project (each component includes
# this file). See ../README.md.

set(2GLORA_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../..")
set(ESPDR_FIRMWARE "${2GLORA_ROOT}/core/esp32s3/components/espdr")
set(2GLORA_MODEM "${2GLORA_ROOT}/core/lora")

# What firmware/Makefile of the vendor gives every application source: no compiler-inserted
# libc calls in code that runs during a capture, literals next to their functions.
set(2GLORA_CFLAGS -std=gnu11 -fno-builtin -fno-tree-loop-distribute-patterns -mtext-section-literals)

# The vendor's memset/memcpy/memmove (component espdr_libc) under their own names, so that the
# code that runs during a capture uses the versions the RAM image was validated with while
# ESP-IDF and newlib keep the ROM's.
set(2GLORA_LIBC_RENAMES -Dmemset=espdr_memset -Dmemcpy=espdr_memcpy -Dmemmove=espdr_memmove)
