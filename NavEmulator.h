#ifndef NAVEMULATOR_H
#define NAVEMULATOR_H

#include "MEKF.h"
#include "Rocket.h"
#include <array>
#include <random>

class NavEmulator {
public:
	NavEmulator();
	MEKF ahrs;
	Rocket rocket;
	int ahrs_updateRateHz;
	double dt_update;

	std::array<std::array<double, 3>, 3> magMeasurementTransform;
	std::array<std::array<double, 3>, 3> gyroMeasurementTransform;
	std::array<double, 3> magBias;
	std::array<double, 3> gyroBias;

	double accelRMSNoise;
	double gyroRMSNoise;
	double magRMSNoise;

	double magFieldIntensity_uT;
	double magDipAngle_deg;

	// Functions
	void initalize(Rocket rocket);
	void update(double simulationTime, Rocket rocket);

	std::array<double, 3> positionArray();
	std::array<double, 3> velocityArray();

	double pitch;
	double yaw;
	double roll;

	std::array<double, 4> orientationQuatArray();

	std::array<double, 3> accelReadingArray();
	std::array<double, 3> gyroReadingArray();
	std::array<double, 3> magReadingArray();

private:
	void initializeSensors();
	void readIMU_Mag(Rocket rocket);
	void calculateEulers();

	std::array<double, 3> expectedMag;

	float position[3];
	float velocity[3];

	float orientationQuat[4];

	float accelRaw[3];
	float gyroRaw[3];
	float magRaw[3];

	float ahrs_lastUpdateTime;
	float ahrs_updateInterval;

	std::mt19937 rng{ std::random_device{}() };
	std::normal_distribution<float> accelNoiseDist;
	std::normal_distribution<float> gyroNoiseDist;
	std::normal_distribution<float> magNoiseDist;
};

#endif // NAVEMULATOR_H