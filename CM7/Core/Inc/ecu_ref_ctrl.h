/* Phase 1 reference controller, pure part: no HAL, no globals, so it is unit-tested on the host (sim/tests/test_ecu_ref_ctrl.py).
 * decode the 0x100 plant-state frame -> LQR law (ctrl_gains.h) -> encode the 0x200 actuator frame.
 * Frame layouts and scales: roadmap section 5.2, identical to sim/can_codec.py. */
#ifndef ECU_REF_CTRL_H
#define ECU_REF_CTRL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ECU_ID_PLANT_STATE 0x100u
#define ECU_ID_ACTUATOR    0x200u

/* sensor: 8 bytes, four little-endian int16: theta [1e-4 rad], theta_dot [1e-3 rad/s], x [1e-4 m], x_dot [1e-3 m/s] */
void  ecu_ref_decode_state(const uint8_t sensor[8], float s[4]);

/* F = -(K . s), clamped to +/- CTRL_FORCE_LIMIT_N (newtons) */
float ecu_ref_law(const float s[4]);

/* out: force int16 [1 mN/LSB] little-endian, alive counter, checksum = b0 ^ b1 ^ b2 ^ 0xA5 */
void  ecu_ref_encode_actuator(float force_n, uint8_t alive, uint8_t out[4]);

/* the three steps in one call */
void  ecu_ref_compute(const uint8_t sensor[8], uint8_t alive, uint8_t out[4]);

#ifdef __cplusplus
}
#endif

#endif /* ECU_REF_CTRL_H */
