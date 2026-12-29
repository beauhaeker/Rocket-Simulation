#include "Logger.h"

Logger::Logger() :
	logInterval(0.0),
	lastSampleLogged(0.0)
{
}

void Logger::initialize(double logIntervalSeconds) {
	logInterval = logIntervalSeconds;
	lastSampleLogged = -logInterval; // Not set to zero so that first data point is logged at t=0
}

void Logger::loggerUpdate(double currentTime, Rocket rocket, RollController controller, NavEmulator navigator) {
	double dt = currentTime - lastSampleLogged;
	if (dt < logInterval) {
		return;
	}

	// Record simulation data -------------------------------------------------------------------------------------

	// Positon for 3D plotter
	position.push_back(rocket.positionInertialFrame);
	// Lateral vectors over time for 2D graphs and animations
	positionOverTime.push_back({ currentTime, rocket.positionInertialFrame[0], rocket.positionInertialFrame[1], rocket.positionInertialFrame[2] });
	velocityOverTime.push_back({ currentTime, rocket.velocityInertialFrame[0], rocket.velocityInertialFrame[1], rocket.velocityInertialFrame[2] });
	accelerationOverTime.push_back({ currentTime, rocket.accelerationInertialFrame[0], rocket.accelerationInertialFrame[1], rocket.accelerationInertialFrame[2] });

	// Calculate magnitudes to log magnitude only
	double velocityMagnitude = tools::vectorMagnitude(rocket.velocityInertialFrame);
	double accelerationMagnitude = tools::vectorMagnitude(rocket.accelerationInertialFrame);
	// Log velocity and acceleration magnitude
	velocityMagnitudeOverTime.push_back({ currentTime, velocityMagnitude });
	accelerationMagnitudeOverTime.push_back({ currentTime, accelerationMagnitude });

	// Log orientation data
	headings.push_back({ currentTime, rocket.headingIntertialFrame[0], rocket.headingIntertialFrame[1], rocket.headingIntertialFrame[2] });
	quaternionOverTime.push_back({ currentTime, rocket.quaternion[0], rocket.quaternion[1], rocket.quaternion[2], rocket.quaternion[3] });
	pitchYawRollOverTime.push_back({ currentTime, rocket.pitch, rocket.yaw, rocket.roll });

	// Log angular vectors
	angularVelocityOverTime.push_back({ currentTime, rocket.omegaBodyFrame[0], rocket.omegaBodyFrame[1], rocket.omegaBodyFrame[2] });
	angularAccelerationOverTime.push_back({ currentTime, rocket.alphaBodyFrame[0], rocket.alphaBodyFrame[1], rocket.alphaBodyFrame[2] });

	// Log controller's commands
	finDeflectionCommandsOverTime.push_back({ currentTime, controller.command[0]});

	

	// Record emulated nav system data ------------------------------------------------------------------------------
	
	mekfPosition.push_back({ currentTime, navigator.positionArray()[0], navigator.positionArray()[1], navigator.positionArray()[2] });
	mekfVelocity.push_back({ currentTime, navigator.velocityArray()[0], navigator.velocityArray()[1], navigator.velocityArray()[2] });
	mekfAcceleration.push_back({ currentTime, navigator.accelReadingArray()[0], navigator.accelReadingArray()[1], navigator.accelReadingArray()[2] });
	
	auto kalmanHeading = tools::rotateVector_B2I(navigator.orientationQuatArray(), { 1.0, 0.0, 0.0 });
	mekfHeadings.push_back({ currentTime, kalmanHeading[0], kalmanHeading[1] , kalmanHeading[2] });

	mekfQuaternion.push_back({ currentTime, navigator.orientationQuatArray()[0], navigator.orientationQuatArray()[1] , navigator.orientationQuatArray()[2] , navigator.orientationQuatArray()[3] });
	mekfPitchYawRoll.push_back({ currentTime, navigator.pitch, navigator.yaw, navigator.roll });


	mekfAangularVelocity.push_back({ currentTime, navigator.gyroReadingArray()[0], navigator.gyroReadingArray()[1] , navigator.gyroReadingArray()[2] });


	lastSampleLogged = currentTime;
}

void Logger::dataDump() {
	// Dump sim data
	tools::write3DToCSV("positions.csv", position);
	tools::write4DToCSV("positionOverTime.csv", positionOverTime);
	tools::write4DToCSV("velocityOverTime.csv", velocityOverTime);
	tools::write4DToCSV("accelerationOverTime.csv", accelerationOverTime);
	tools::write2DToCSV("velocityMagnitudeOverTime.csv", velocityMagnitudeOverTime);
	tools::write2DToCSV("accelerationMagnitudeOverTime.csv", accelerationMagnitudeOverTime);
	tools::write4DToCSV("headingsOverTime.csv", headings);
	tools::write5DToCSV("quaternionOverTime.csv", quaternionOverTime);
	tools::write4DToCSV("pitchYawRollOverTime.csv", pitchYawRollOverTime);
	tools::write4DToCSV("angularVelocityOverTime.csv", angularVelocityOverTime);
	tools::write4DToCSV("angularAccelerationOverTime.csv", angularAccelerationOverTime);
	tools::write2DToCSV("finDeflectionCommandsOverTime.csv", finDeflectionCommandsOverTime);

	// Dump emulated navigation system dat
	tools::write4DToCSV("mekfPositions.csv", mekfPosition);
	tools::write4DToCSV("mekfVelocities.csv", mekfVelocity);
	tools::write4DToCSV("mekfAccelerations.csv", mekfAcceleration);
	tools::write4DToCSV("mekfHeadings.csv", mekfHeadings);
	tools::write4DToCSV("mekfAngularVelocity.csv", mekfAangularVelocity);
	tools::write4DToCSV("mekfPitchYawRoll.csv", mekfPitchYawRoll);
	tools::write5DToCSV("mekfQuaternion.csv", mekfQuaternion);
}