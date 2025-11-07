// Copyright (c) 2023 Oleg Kalachev <okalachev@gmail.com>
// Repository: https://github.com/okalachev/flix

// In-RAM logging

#include "vector.h"

#define LOG_RATE 100
#define LOG_DURATION 9
#define LOG_PERIOD 1.0 / LOG_RATE
#define LOG_SIZE LOG_DURATION * LOG_RATE

float tFloat;
//Vector attitudeEuler;
//Vector attitudeTargetEuler;

extern float   uM_roll;             // điều khiển kênh roll (gốc)
extern float   uM_pitch;
extern float targetRoll;
extern float targetPitch;

static constexpr float RAD2DEG = 180.0f / 3.14159265358979323846f;

// --- các biến sẽ ghi ra CSV ---
float roll_deg;              // độ
float pitch_deg;
float rollRate;          // độ/giây

float u_roll;                // = uM_roll * 10
float u_pitch;                // = uM_roll * 10

struct LogEntry {
	const char *name;
	float *value;
};

LogEntry logEntries[] = {
	{"t", 								&tFloat},
  {"u_roll",            &u_roll},
	{"u_pitch",           &u_pitch},
	{"Roll",            &roll_deg},
	{"Pitch",           &pitch_deg},
	{"rollRate", &rollRate}
};

const int logColumns = sizeof(logEntries) / sizeof(logEntries[0]);
float logBuffer[LOG_SIZE][logColumns];

void prepareLogData() {
	tFloat = t;
	// attitudeEuler = attitude.toEuler();
	// attitudeTargetEuler = attitudeTarget.toEuler();

	roll_deg        = roll_H * RAD2DEG;
	pitch_deg        = pitch_H * RAD2DEG;
  ///rollTarget_deg  = targetRoll* RAD2DEG;
  rollRate        = rates.x  * RAD2DEG;      // p -> deg/s

  u_roll = uM_roll * 100.0f;
	u_pitch= uM_pitch * 100.0f;
}

void logData() {
	if (!armed) return;
	static int logPointer = 0;
	static double logTime = 0;
	if (t - logTime < LOG_PERIOD) return;
	logTime = t;

	prepareLogData();

	for (int i = 0; i < logColumns; i++) {
		logBuffer[logPointer][i] = *logEntries[i].value;
	}

	logPointer++;
	if (logPointer >= LOG_SIZE) {
		logPointer = 0;
	}
}

void dumpLog() {
	// Print header
	for (int i = 0; i < logColumns; i++) {
		print("%s%s", logEntries[i].name, i < logColumns - 1 ? "," : "\n");
	}
	// Print data
	for (int i = 0; i < LOG_SIZE; i++) {
		if (logBuffer[i][0] == 0) continue; // skip empty records
		for (int j = 0; j < logColumns; j++) {
			print("%g%s", logBuffer[i][j], j < logColumns - 1 ? "," : "\n");
		}
	}
}
