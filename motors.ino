// Copyright (c) 2023 Oleg Kalachev <okalachev@gmail.com>
// Repository: https://github.com/okalachev/flix

// Motors output control using MOSFETs
// In case of using ESCs, change PWM_STOP, PWM_MIN and PWM_MAX to appropriate values in μs, decrease PWM_FREQUENCY (to 400)

#include "util.h"

#define MOTOR_0_PIN 3 // rear left
#define MOTOR_1_PIN 6 // rear right
#define MOTOR_2_PIN 5 // front right
#define MOTOR_3_PIN 4 // front left

#define PWM_FREQUENCY 20000
#define PWM_RESOLUTION 10
#define PWM_STOP 0
#define PWM_MIN 0
#define PWM_MAX (1000000 / PWM_FREQUENCY)

// Motors array indexes:
const int MOTOR_REAR_LEFT = 0;
const int MOTOR_REAR_RIGHT = 1;
const int MOTOR_FRONT_RIGHT = 2;
const int MOTOR_FRONT_LEFT = 3;

void setupMotors() {
	print("Setup Motors\n");

	// configure pins
  bool ok0 = ledcAttach(MOTOR_0_PIN, PWM_FREQUENCY, PWM_RESOLUTION);
  bool ok1 = ledcAttach(MOTOR_1_PIN, PWM_FREQUENCY, PWM_RESOLUTION);
  bool ok2 = ledcAttach(MOTOR_2_PIN, PWM_FREQUENCY, PWM_RESOLUTION);
  bool ok3 = ledcAttach(MOTOR_3_PIN, PWM_FREQUENCY, PWM_RESOLUTION);
  print("LEDC attach: M0=%d M1=%d M2=%d M3=%d (f=%dHz, res=%d)\n",
        ok0, ok1, ok2, ok3, PWM_FREQUENCY, PWM_RESOLUTION);

	sendMotors();
	print("Motors initialized\n");
}
int getDutyCycle(float value) {
	value = constrain(value, 0, 1);
	//print("getDutyCycle %f (%d,%d)", value, PWM_MIN, PWM_MAX);
	float pwm = mapff(value, 0, 1, PWM_MIN, PWM_MAX);
	//print(" %f ", pwm);
	if (value == 0) pwm = PWM_STOP;
	float duty = mapff(pwm, 0, 1000000 / PWM_FREQUENCY, 0, (1 << PWM_RESOLUTION) - 1);
	//print(" %f ", duty);
	return round(duty);
}

void sendMotors() {
	ledcWrite(MOTOR_0_PIN, getDutyCycle(motors[0]));
	ledcWrite(MOTOR_1_PIN, getDutyCycle(motors[1]));
	ledcWrite(MOTOR_2_PIN, getDutyCycle(motors[2]));
	ledcWrite(MOTOR_3_PIN, getDutyCycle(motors[3]));
}

bool motorsActive() {
	return motors[0] != 0 || motors[1] != 0 || motors[2] != 0 || motors[3] != 0;
}

void testMotor(int n) {
		print("Testing motor %d\n", n);
	motors[n] = 0.0;
	delay(50); // ESP32 may need to wait until the end of the current cycle to change duty https://github.com/espressif/arduino-esp32/issues/5306
  float pw = 0;
  while (pw < 1){
  	motors[n] = pw;
    sendMotors();
    print("pw =%f %d\n", pw, getDutyCycle(motors[n])); 
    pw +=0.02;
    pause(1);
  }
	motors[n] = 0;
  sendMotors();
	print("Done\n");
}