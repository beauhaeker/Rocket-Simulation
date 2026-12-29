#ifndef CONTROL_H
#define CONTROL_H

#include "Rocket.h"
#include <array>

// SEE IMPLEMENTATIONS IN .CPP FILE

class RollController {
public:
	RollController(); // Necessary constructor
	// Controller roll setpoint in radians
	double setPoint; 
	// P, D, and I gains
	double kp;
	double kd;
	double ki;

	bool enabled;

	double distanceToTarget; 

	// MARTY EDITS BELOW
	double kpQ; //quaternion prop control

	array<double, 3> setRate; //Controller rate setpoint (rads/sec)
	array<double, 4> setRateQuat; //Controller rate setpoint in quaternion form
	array<double, 4> qMConj; //conj measured quat
	array<double, 4> qErr; //Error quaternion
	array<double, 3> comRate; //commanded rate ()
	array<double, 4> comAng; //commanded angle
	array<double, 4> qRateM; //COMMANDED RATE
	array<double, 4> Uthetaxyz; //
	array<double, 4> UthetaxyzS; //shortest path
	array<double, 4> qWerrS; //quaternion shortest error rotation
	array<double, 3> servoxyz; //Servo commands for each rotation axis
	array<double, 4> qMOmV; //measured quat

	// For roll control every fin is commanded to the same angle, so we just use this one variable to keep track of it
	array<double, 4> command;

	//void initialize(int updateRate); // Gains are set in here, as well as the expected update rate
	//void updateController(Rocket rocket, double currentTime); // Updates error values
	std::array<double, 4> controlAngles(); // Returns a 4D vector which has all the individual fin commands
	// MARTY EDITS
	void attitudeController(Rocket rocket);//Returns a 3D vector with all euler Rate setpoints
	void initialize3D(int updateRate); // Gains are set in here, as well as the expected update rate
	void updateController3D(Rocket rocket, double currentTime); // Updates error values
	void targetWaypoint(Rocket rocket, array<double, 3> targetPoint);
private:
	// P, D, and I errors
	double ep;
	double ed;
	double ei;

	//MARTY EDITS
	array<double, 3> ep3;
	array<double, 3> ed3;
	array<double, 3> ei3;

	array<double, 3> kp3;
	array<double, 3> kd3;
	array<double, 3> ki3;

	// Multiples errors by the gains and return that value (See implementation in controlAngles() function in .cpp file)
	void PID();

	// Used to maintain the update rate
	double updateInterval;
	double lastUpdateTime;
};

#endif // CONTROL_H