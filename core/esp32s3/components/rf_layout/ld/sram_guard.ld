/* Stops the link when the image would collide with the ADC capture banks (0x3FCB0000..0x3FCF0000,
   see rf_layout.c). Linked by components/rf_layout through target_link_options(-T). */

/* Code: the banks' instruction alias starts at 0x403A0000. */
ASSERT(_iram_end <= 0x403a0000, "RF capture banks overlap IRAM code")
/* Static data must end below the banks. */
ASSERT(_data_end <= 0x3fcb0000, "RF capture banks overlap .data")
ASSERT(_bss_end <= 0x3fcb0000, "RF capture banks overlap .bss")
/* The reservation of rf_layout.c must have reached the heap's reserved table. An archive
   member is only extracted when something references a symbol in it; rf_layout_init() is that
   reference. IDF brings four entries of its own, ours is the fifth. */
ASSERT(soc_reserved_memory_region_end - soc_reserved_memory_region_start >= 8 * 5,
       "RF capture banks reservation is missing from the heap reserved table")
