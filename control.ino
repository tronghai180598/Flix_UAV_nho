// Copyright (c) 2023 Oleg Kalachev <okalachev@gmail.com>
// Repository: https://github.com/okalachev/flix

// Flight control

#include "vector.h"
#include "quaternion.h"
#include "pid.h"
#include "lpf.h"
#include "util.h"
#include "kren_ctrl.hpp"
#include "kren_model.hpp"
extern float roll_H;
extern float pitch_H;
extern float uc;
KrenCtrl ctrl_roll = KrenCtrl();
KrenCtrl ctrl_pitch = KrenCtrl();
static float targetRoll  = 0.0f;
static float targetPitch = 0.0f;
static float targetYaw   = 0.0f;
static float yawHold     = 0.0f;
float uM_roll = 0.0f;   // đầu ra bộ điều khiển roll (uM)
float uM_pitch = 0.0f;  // đầu ra bộ điều khiển pitch (uM)
KrenMdl mdl_roll = KrenMdl();
KrenMdl mdl_pitch = KrenMdl();
extern float u_ck;
float roll_sp=0.0f, pitch_sp=0.0f, yaw_sp=0.0f;
float gUM2TORQUE = 0.10f;
float gTORQUE_MAX = 0.20f;

#define PITCHRATE_P 0.05
#define PITCHRATE_I 0.2
#define PITCHRATE_D 0.001
#define PITCHRATE_I_LIM 0.3
#define ROLLRATE_P PITCHRATE_P
#define ROLLRATE_I PITCHRATE_I
#define ROLLRATE_D PITCHRATE_D
#define ROLLRATE_I_LIM PITCHRATE_I_LIM
#define YAWRATE_P 0.3
#define YAWRATE_I 0.0
#define YAWRATE_D 0.0
#define YAWRATE_I_LIM 0.3
#define ROLL_P 6
#define ROLL_I 0
#define ROLL_D 0
#define PITCH_P ROLL_P
#define PITCH_I ROLL_I
#define PITCH_D ROLL_D
#define YAW_P 3
#define PITCHRATE_MAX radians(360)
#define ROLLRATE_MAX radians(360)
#define YAWRATE_MAX radians(300)
#define TILT_MAX radians(30)
#define RATES_D_LPF_ALPHA 0.2 // cutoff frequency ~ 40 Hz

const int MANUAL = 0, ACRO = 1, STAB = 2, AUTO = 3; // flight modes
int mode = STAB;
bool armed = false;

PID rollRatePID(ROLLRATE_P, ROLLRATE_I, ROLLRATE_D, ROLLRATE_I_LIM, RATES_D_LPF_ALPHA);
PID pitchRatePID(PITCHRATE_P, PITCHRATE_I, PITCHRATE_D, PITCHRATE_I_LIM, RATES_D_LPF_ALPHA);
PID yawRatePID(YAWRATE_P, YAWRATE_I, YAWRATE_D);
PID rollPID(ROLL_P, ROLL_I, ROLL_D);
PID pitchPID(PITCH_P, PITCH_I, PITCH_D);
PID yawPID(YAW_P, 0, 0);
Vector maxRate(ROLLRATE_MAX, PITCHRATE_MAX, YAWRATE_MAX);
float tiltMax = TILT_MAX;

Quaternion attitudeTarget;
Vector ratesTarget;
Vector ratesExtra; // feedforward rates
Vector torqueTarget;
float thrustTarget;
static int g_lastUck = -1;
extern const int MOTOR_REAR_LEFT, MOTOR_REAR_RIGHT, MOTOR_FRONT_RIGHT, MOTOR_FRONT_LEFT;
extern float controlRoll, controlPitch, controlThrottle, controlYaw, controlMode;

inline const char* getCtrlName(int u) {
  switch (u) {
    case 1: return "P-PID";
    case 2: return "PD-PI";
    default: return "Another controller";
  }
}
void printh() {
  // ánh xạ mềm cho giá trị float của u_ck: [1±0.5] -> 1, [2±0.5] -> 2
  int u = (u_ck < 1.5f ? 1 : (u_ck < 2.5f ? 2 : 0));
  print(getCtrlName(u));
}


void control() {
	int u     = (u_ck < 1.5f ? 1 : (u_ck < 2.5f ? 2 : 0));
	if (u != g_lastUck) {
	if (u == 1) {
		printf("[%.3f] CONTROL -> Kalachev\n", t);
	} else if (u == 2) {
		printf("[%.3f] CONTROL -> MyCtrl(%s)\n", t);
		// reset trạng thái chỉ khi vào bộ của bạn
		ctrl_roll.reset();
		ctrl_pitch.reset();
	}
	g_lastUck = u;
  }
	interpretControls();
	failsafe();
	controlAttitude();
  if (u_ck ==1){
    controlRates();
  }
	controlTorque();
}

void interpretControls() {
	// NOTE: put ACRO or MANUAL modes there if you want to use them
	if (controlMode < 0.25) mode = STAB;
	if (controlMode < 0.75) mode = STAB;
	if (controlMode > 0.75) mode = STAB;

	if (mode == AUTO) return; // pilot is not effective in AUTO mode

	if (controlThrottle < 0.05 && controlYaw > 0.95) armed = true; // arm gesture
	if (controlThrottle < 0.05 && controlYaw < -0.95) armed = false; // disarm gesture

	thrustTarget = controlThrottle;
	thrustTarget = constrain(thrustTarget, 0.0f, 1.0f);

	// if (mode == STAB) {
	// 	float yawTarget = attitudeTarget.getYaw();
	// 	if (!armed || invalid(yawTarget) || controlYaw != 0) yawTarget = attitude.getYaw(); // reset yaw target
	// 	attitudeTarget = Quaternion::fromEuler(Vector(controlRoll * tiltMax, controlPitch * tiltMax, yawTarget));
	// 	ratesExtra = Vector(0, 0, -controlYaw * maxRate.z); // positive yaw stick means clockwise rotation in FLU
	// }

	// if (mode == ACRO) {
	// 	attitudeTarget.invalidate(); // skip attitude control
	// 	ratesTarget.x = controlRoll * maxRate.x;
	// 	ratesTarget.y = controlPitch * maxRate.y;
	// 	ratesTarget.z = -controlYaw * maxRate.z; // positive yaw stick means clockwise rotation in FLU
	// }

	// if (mode == MANUAL) { // passthrough mode
	// 	attitudeTarget.invalidate(); // skip attitude control
	// 	ratesTarget.invalidate(); // skip rate control
	// 	torqueTarget = Vector(controlRoll, controlPitch, -controlYaw) * 0.01;
	// }
}

void controlAttitude() {
  static int lastMode = -1;
  int modeNow = (int)u_ck;
  if (modeNow != lastMode) {
    ctrl_roll.reset();
    ctrl_pitch.reset();
    lastMode = modeNow;
  }
	if (u_ck == 1 ){
		float yawTarget = attitudeTarget.getYaw();
		if (!armed || invalid(yawTarget) || controlYaw != 0) yawTarget = attitude.getYaw(); // reset yaw target
		attitudeTarget = Quaternion::fromEuler(Vector(controlRoll * tiltMax, controlPitch * tiltMax, yawTarget));
		ratesExtra = Vector(0, 0, -controlYaw * maxRate.z); // positive yaw stick means clockwise rotation in FLU
		if (!armed || attitudeTarget.invalid() || thrustTarget < 0.1) return; // skip attitude control

		const Vector up(0, 0, 1);
		Vector upActual = Quaternion::rotateVector(up, attitude);
		Vector upTarget = Quaternion::rotateVector(up, attitudeTarget);

		Vector error = Vector::rotationVectorBetween(upTarget, upActual);

		ratesTarget.x = rollPID.update(error.x) + ratesExtra.x;
		ratesTarget.y = pitchPID.update(error.y) + ratesExtra.y;

		float yawError = wrapAngle(attitudeTarget.getYaw() - attitude.getYaw());
		ratesTarget.z = yawPID.update(yawError) + ratesExtra.z;
}
	else if (u_ck == 2){
		roll_sp  = controlRoll  * tiltMax; // rad user muốn
    pitch_sp = controlPitch * tiltMax; // rad user muốn
    
    float mag = sqrtf(roll_sp * roll_sp + pitch_sp * pitch_sp);
    
    if (mag > tiltMax && mag > 1e-6f) {
        float scale = tiltMax / mag;
        roll_sp  *= scale;
        pitch_sp *= scale;
    }
    targetRoll  = roll_sp;
    targetPitch = pitch_sp;
    targetYaw = -controlYaw * YAWRATE_MAX;
		uM_roll  = ctrl_roll.updateCtrl (dt, targetRoll,  roll_H,  rates.x);
		uM_pitch = ctrl_pitch.updateCtrl(dt, targetPitch, pitch_H,  rates.y);
    torqueTarget.x = constrain(gUM2TORQUE * uM_roll,  -gTORQUE_MAX, gTORQUE_MAX);
    torqueTarget.y = constrain(gUM2TORQUE * uM_pitch, -gTORQUE_MAX, gTORQUE_MAX);
    float error = targetYaw - rates.z;   // (we'll fix this in step 2)
    torqueTarget.z = yawRatePID.update(error);
	}
	  else {
  }
}

void controlRates() {
  if (u_ck ==1){
    if (!armed || ratesTarget.invalid() || thrustTarget < 0.1) return; // skip rates control
    Vector error = ratesTarget - rates;
    // Calculate desired torque, where 0 - no torque, 1 - maximum possible torque
    torqueTarget.x = rollRatePID.update(error.x);
    torqueTarget.y = pitchRatePID.update(error.y);
    torqueTarget.z = yawRatePID.update(error.z);
  }
}

void controlTorque() {
	if (!torqueTarget.valid()) return; // skip torque control

	if (!armed) {
		memset(motors, 0, sizeof(motors)); // stop motors if disarmed
		return;
	}

	if (thrustTarget < 0.1) {
		motors[0] = 0.1; // idle thrust
		motors[1] = 0.1;
		motors[2] = 0.1;
		motors[3] = 0.1;
		return;
	}

	motors[MOTOR_FRONT_LEFT] = thrustTarget + torqueTarget.x - torqueTarget.y + torqueTarget.z;
	motors[MOTOR_FRONT_RIGHT] = thrustTarget - torqueTarget.x - torqueTarget.y - torqueTarget.z;
	motors[MOTOR_REAR_LEFT] = thrustTarget + torqueTarget.x + torqueTarget.y - torqueTarget.z;
	motors[MOTOR_REAR_RIGHT] = thrustTarget - torqueTarget.x + torqueTarget.y + torqueTarget.z;

	motors[0] = constrain(motors[0], 0, 1);
	motors[1] = constrain(motors[1], 0, 1);
	motors[2] = constrain(motors[2], 0, 1);
	motors[3] = constrain(motors[3], 0, 1);
}

const char* getModeName() {
	switch (mode) {
		case MANUAL: return "MANUAL";
		case ACRO: return "ACRO";
		case STAB: return "STAB";
		case AUTO: return "AUTO";
		default: return "UNKNOWN";
	}
}