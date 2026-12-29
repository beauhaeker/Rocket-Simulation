#ifndef LOGGER_H
#define LOGGER_H

#include "Tools.h"
#include "Rocket.h"
#include "RollController.h"
#include "NavEmulator.h"

class Logger {
public:
	Logger();
	double logInterval;
	void initialize(double logIntervalSeconds);
	void loggerUpdate(double currentTime, Rocket rocket, RollController controller, NavEmulator navigator);
	void dataDump();
private:
	double lastSampleLogged;

	// Vectors for data collection of simulation variables
	std::vector<array<double, 3>> position;
	std::vector<array<double, 4>> positionOverTime;
	std::vector<array<double, 4>> velocityOverTime;
	std::vector<array<double, 4>> accelerationOverTime;
	std::vector<array<double, 2>> velocityMagnitudeOverTime;
	std::vector<array<double, 2>> accelerationMagnitudeOverTime;
	std::vector<array<double, 4>> headings;
	std::vector<array<double, 5>> quaternionOverTime;
	std::vector<array<double, 4>> pitchYawRollOverTime;
	std::vector<array<double, 4>> angularVelocityOverTime;
	std::vector<array<double, 4>> angularAccelerationOverTime;
	std::vector<array<double, 2>> finDeflectionCommandsOverTime;

	// Vectors for data collection of nav-emulated variables
	std::vector<array<double, 4>> mekfPosition;
	std::vector<array<double, 4>> mekfVelocity;
	std::vector<array<double, 4>> mekfAcceleration;
	std::vector<array<double, 4>> mekfHeadings;
	std::vector<array<double, 5>> mekfQuaternion;
	std::vector<array<double, 4>> mekfPitchYawRoll;
	std::vector<array<double, 4>> mekfAangularVelocity;
};

#endif // LOGGER_H