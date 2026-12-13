/* Build-time switches of the kernel port. Everything is OFF by default, so the Phase 1 firmware is unchanged.
 * The kernel variants (FPU test, EDF order, control task) are chosen at RUN time by the selector word, see kport.h;
 * one ELF serves all Renode checks. */
#ifndef KERNEL_CONFIG_H
#define KERNEL_CONFIG_H

/* The port is compiled in when the CM7 CMake option KERNEL_PORT is ON (default ON; it changes nothing until selected). */
/* #define KERNEL_PORT */

#endif /* KERNEL_CONFIG_H */
