/**
 * Automatically start the L1 failure-mode controller
 *
 * The controller remains idle outside the L1 position and altitude
 * failure modes.
 *
 * @boolean
 * @group L1 Adaptive Control
 */
PARAM_DEFINE_INT32(L1_FAIL_EN, 1);

/**
 * Motor 1 remaining thrust in L1 failure modes
 *
 * This fraction sets the remaining Motor 1 thrust only while either L1 failure
 * mode is selected. A value of 1 keeps full thrust, 0.5 keeps 50 percent, and 0
 * fully disables Motor 1. The simulated motor-speed command is scaled by the
 * square root of this value because rotor thrust is proportional to speed
 * squared. Outside these modes the thrust scale is always 1.
 *
 * @unit norm
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.05
 * @group L1 Adaptive Control
 */
PARAM_DEFINE_FLOAT(L1_MOT1_SCALE, 0.8f);
