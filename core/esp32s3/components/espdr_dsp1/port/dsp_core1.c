/*
 * The decimator's second copy, for core 1. firmware/Makefile of the vendor compiles src/dsp.c a
 * second time as dsp_core1.o, with another function name, another code section and the tap
 * tables left to the first copy. ESP-IDF compiles that here instead: the vendor's dsp.c is
 * included unmodified, under the same three macros. (PlatformIO names an object file after the
 * source's base name, so one source path cannot be compiled twice in a project.)
 */
#define DSP_TAPS_EXTERN
#define DSP_FUNC dsp_unit_core1
#define DSP_ATTR __attribute__((section(".core1_text")))
#include "../../espdr/src/dsp.c"
