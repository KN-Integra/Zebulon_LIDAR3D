//
// Created by Matieusz on 11.10.2026.
//

#ifndef PICOW_PROJEKT_HELPERS_HXX
#define PICOW_PROJEKT_HELPERS_HXX
#include <cmath>
#include <cstdint>

#include "hardware/watchdog.h"

inline volatile uint32_t heartbeat = 0;


void enableWatchdog(long unsigned int timeout) {
	static uint32_t count = 0;
	count++;
	if (count > 1) {
		watchdog_enable(timeout, true);
	}
}

void heartbeat1() {
	static uint32_t lastHeartbeat = 0;

	if (heartbeat != lastHeartbeat) {
		watchdog_update();
	}
	heartbeat++;
	lastHeartbeat = heartbeat;
}

void heartbeat2() {
	static uint32_t lastHeartbeat = 0;

	if (heartbeat != lastHeartbeat) {
		watchdog_update();
	}
	heartbeat++;
	lastHeartbeat = heartbeat;
}


struct Vec3d {
	double x, y, z;

	void normalize() {
		const double len = length();
		x                /= len;
		y                /= len;
		z                /= len;
	}

	Vec3d normalized() const {
		const float len = length();
		return Vec3d{.x = x, .y = y, .z = z};
	}

	double length() const {
		return sqrt(x * x + y * y + z * z);
	}
};


inline Vec3d sphericalToXYZ(double r, double theta, double phi) {
	return {
		r * std::sin(theta) * std::cos(phi),
		r * std::sin(theta) * std::sin(phi),
		r * std::cos(theta)
	};
}

void init_blink() {
	pinMode(LED_BUILTIN, OUTPUT);
	for (int i = 0; i < 5; i++) {
		digitalWrite(LED_BUILTIN, LOW);
		delay(100);
		digitalWrite(LED_BUILTIN, HIGH);
		delay(100);
	}
}

#endif //PICOW_PROJEKT_HELPERS_HXX
