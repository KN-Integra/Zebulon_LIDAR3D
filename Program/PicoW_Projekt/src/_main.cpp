#include <RPLidar.h>

#include "AccelStepper.h"
#include "helpers.hxx"


static RPLidar lidar;


#define RPLIDAR_MOTOR 2
#define RLIDAR_TX 8
#define RLIDAR_RX 9

#define STEP_PIN 14
#define DIR_PIN 15
#define STEPPER_ROT_FREQ 10		    //Hz

#define MIN_DISTANCE 2000		    //mm
#define MIN_QUALITY 10
#define STEP_TO_DEG 0.1125			// deg


#define STEPS_TO_ANGLE(steps) (( STEP_TO_DEG * steps)%360)

constexpr float stepper_speed = (STEPPER_ROT_FREQ * 360) / STEP_TO_DEG;

AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN,DIR_PIN);

void setup() {
	Serial.begin(115200);
	Serial.print("SETUP START");
	pinMode(LED_BUILTIN, OUTPUT);
	digitalWrite(LED_BUILTIN, 1);
	enableWatchdog(10000);

	stepper.setMaxSpeed(1000);
	stepper.setSpeed(600);
	//stepper.setAcceleration(1000000);
}

void blink(unsigned long long t = 1000) {
	static unsigned long last  = 0;
	static bool          state = 1;

	if (millis() - last >= t) {
		last  = millis();
		state = !state;
		digitalWrite(LED_BUILTIN, state);
	}
}

void loop() {
	heartbeat1();
	stepper.runSpeed();
}

void setup1() {
	Serial.begin(115200);
	Serial.print("SETUP1 START");
	pinMode(RPLIDAR_MOTOR, OUTPUT);
	analogWrite(RPLIDAR_MOTOR, 127);

	delay(2000);
	Serial.begin(115200);
	unsigned long t0 = millis();
	while (!Serial && millis() - t0 < 3000) {
	}

	Serial.println();
	Serial.println("=== RPLidar EXPRESS test ===");


	Serial2.setRX(RLIDAR_RX);
	Serial2.setTX(RLIDAR_TX);

	lidar.begin(Serial2, 115200);


	rplidar_response_device_info_t info;

	u_result ans = lidar.getDeviceInfo(info, 2000);

	if (IS_OK(ans)) {
		Serial.print("model:    ");
		Serial.println(info.model);
		Serial.print("firmware: ");
		Serial.println(info.firmware_version);
		Serial.print("hardware: ");
		Serial.println(info.hardware_version);
		Serial.print("serial:   ");
		for (int i = 0; i < 16; i++) {
			if (info.serialnum[i] < 0x10) Serial.print('0');
			Serial.print(info.serialnum[i], HEX);
		}
		Serial.println();
	} else {
		Serial.print("getDeviceInfo failed: 0x");
		Serial.println(ans, HEX);
	}


	ans = lidar.startScan(SCAN, 2000);
	if (IS_FAIL(ans)) {
		Serial.print("startScan(EXPRESS) failed: 0x");
		Serial.println(ans, HEX);
		Serial.println("falling back to SCAN...");
		ans = lidar.startScan(SCAN, 2000);
		if (IS_FAIL(ans)) {
			Serial.print("startScan(SCAN) failed: 0x");
			Serial.println(ans, HEX);
			while (1) { delay(1000); }
		}
	}


	enableWatchdog(10000);
}

void loop1() {
	static unsigned long points     = 0;
	static unsigned long lastReport = 0;
	static unsigned long lastPrint  = 0;

	u_result ans = lidar.waitPoint(5000);
	//Serial.println(ans);
	if (millis() - lastReport > 10000) {
		lastReport = millis();
		Serial.print("p/s: ");
		Serial.println(points / 10);
		points = 0;
	}
	if (IS_OK(ans)) {
		//Serial.println("asd");
		points++;
		if (millis() - lastReport > 10000) {
			lastReport = millis();
			Serial.print("p/s: ");
			Serial.println(points / 10);
			points = 0;
		}
		const auto &p = lidar.getCurrentPoint();

		if (p.quality > 100) {
			Serial.print(p.startBit ? "S " : "  ");
			Serial.print(p.angle, 2);
			Serial.print(" ");
			Serial.print(p.distance, 1);
			Serial.print(" ");
			Serial.println(p.quality);
		}
	} else if (ans == RESULT_OPERATION_TIMEOUT) {
	} else {
		Serial.print("waitPoint error: 0x");
		Serial.println(ans, HEX);
	}
	heartbeat1();
}
