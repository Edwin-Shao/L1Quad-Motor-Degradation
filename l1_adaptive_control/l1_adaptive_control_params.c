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
 * 1.0 keeps full thrust, 0.8 keeps 80 percent, and 0.0 commands no thrust.
 * The HITL SIH motor model is linear, so this value is applied directly to
 * the final Motor 1 actuator command.
 *
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.05
 * @group L1 Adaptive Control
 */
PARAM_DEFINE_FLOAT(L1_MOT1_SCALE, 0.8f);
