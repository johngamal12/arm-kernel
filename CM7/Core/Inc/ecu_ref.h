/* Phase 1 reference controller on the M7: a plain loop, no kernel (P1.8).
 * Built when ECU_REF_LOOP is defined (CMake option, default ON; see tools/apply_ecu_ref.py).
 * Needs the FDCAN controller started with RX FIFO 0 configured (the P1.7 CAN probe does that). */
#ifndef ECU_REF_H
#define ECU_REF_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

extern volatile uint32_t g_ref_rx_frames;    /* 0x100 frames handled                      */
extern volatile uint32_t g_ref_rx_ignored;   /* frames with another ID, length or format  */
extern volatile uint32_t g_ref_tx_errors;    /* 0x200 frames the TX FIFO refused          */

void ecu_ref_init(void);   /* once, after the FDCAN controller is started */
void ecu_ref_poll(void);   /* call from while(1): one 0x200 frame for every 0x100 frame received */

#ifdef __cplusplus
}
#endif

#endif /* ECU_REF_H */
