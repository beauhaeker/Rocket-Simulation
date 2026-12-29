#ifndef ROCKET_H
#define ROCKET_H

#include "Tools.h"
#include "Fins.h"
#include "CTI_F31.h"
#include "Body.h"
#include "Actuator.h"
#include "Part.h"

class Rocket {
public:
	Rocket();

	// Used for constant velocity testing
	bool enableMotor;
	bool enableDrag;
	bool enableGravity;

	// Environmental conditions of flight
	double airDensity;
	array<double, 3> windInertialFrame; // Wind velocity in inertial frame, used to calculate air velocity in body frame
	array<double, 3> windBodyFrame; // Wind velocity in body frame, calculated from windInertialFrame and rocket heading
	array<double, 3> initialHeading;
	double railLength;

	double mass;
	std::array<std::array<double, 3>, 3> inertiaMatrix;
	double CGcenterLinePosition; 

	double bodyLength;
	double bodyRadius;

	double motorStickout; // Distance motor nozzle extends beyond the rocket's aft end
	double finCenterLinePosition; // Distance from the nose tip to leading edge of root chord, used to calculate moment arm of fin lift about CG

	double finRootChordLength;
	double finTipChordLength;
	double finSpan;
	double finSweepLength; // Distance from leading edge of root chord to leading edge of tip chord

	// Rocket components
	CTI_F31 motor;
	Fins fins;
	Body body;
	Actuator fin1Actuator;
	Actuator fin2Actuator;
	Actuator fin3Actuator;
	Actuator fin4Actuator;
	
	// Body Reference Frame Forces and Moments
	array<double, 3> sumForcesBodyFrame;
	array<double, 3> sumMomentsBodyFrame;

	// Body Frame Kinematics
	array<double, 3> velocityBodyFrame;
	array<double, 3> accelerationBodyFrame;
	array<double, 3> omegaBodyFrame;
	array<double, 3> alphaBodyFrame;
	
	// Inertial Reference Frame Forces and Moments
	array<double, 3> sumForcesInertialFrame;
	array<double, 3> sumMomentsInertialFrame;

	// Inertial Frame Kinematics
	array<double, 3> headingIntertialFrame;
	array<double, 3> positionInertialFrame;
	array<double, 3> velocityInertialFrame;
	array<double, 3> accelerationInertialFrame;

	// Orientaiton quaternion 
	array<double, 4> quaternion; 

	// Euler angles
	double yaw;
	double pitch;
	double roll;


	void disableRail();	
	void addPart(double partAxialLocation, double partMass, double partI_xx, double part_Iyy, double part_Izz);
	void initialize();
	void setHeading(array<double, 3> heading);
	void update(double timeStep, array<double, 4> commandedFinAngles);
private:
	std::vector<Part> parts;
	
	bool leftPad; // At beginning of simulation, don't start doing updates until the thrust is positive
	bool leftRail; // Used in simulateRail
	
	void calculateMass();
	void calculateCG();
	void calculateInertiaMatrix();
	void calculateSumForcesAndMoments();
	void calculateAccelerations();
	void calculateEulers();
	
	void simulateRail();
};


#endif // ROCKET_H
