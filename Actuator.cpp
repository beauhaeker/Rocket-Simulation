#include "Actuator.h"

// Simulates an actuator with no delay but finite speed

Actuator::Actuator() {
	// Limits currently set to +/- 1.57 radians
	maxLimit = 1.57;
	minLimit = -1.57;

	// Servo speed in rad/s
	rate = 4.5;

	// Self Explanatory
	commandedPosition = 0.0;
	currentPosition = 0.0;
}

void Actuator::setPosition(double position) {
	if (position > maxLimit) {
		position = maxLimit;
	}
	else if (position < minLimit) {
		position = minLimit;
	}
	currentPosition = position;
	commandedPosition = position;
}

void Actuator::actuate(double command, double timeStep) {
	// Limit the command to the max and min limits
	if (command > maxLimit) {
		command = maxLimit;
	}
	else if (command < minLimit) {
		command = minLimit;
	}
	// Calculate the position change based on the rate and time step
	double positionChange = rate * timeStep;
	// Update the current position towards the commanded position
	if (currentPosition < command) {
		currentPosition += positionChange;
		if (currentPosition > command) {
			currentPosition = command;
		}
	}
	else if (currentPosition > command) {
		currentPosition -= positionChange;
		if (currentPosition < command) {
			currentPosition = command;
		}
	}
	commandedPosition = currentPosition;
}

double Actuator::getPosition() {
	return currentPosition;
}