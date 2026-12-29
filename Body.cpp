#include "Body.h"

// Everything here is for a fineness ratio of 10.94. This needs to be completely reconstructed if other fineness ratios are desired

Body::Body() :
	airDensity(1.225),
	CGcenterLinePosition(0.0),
	radius(0.0),
	dragCoefficient(0.352),
	bodyAOA(0.0),
	a_1_liftCalcTerm(2.2918),
	a_2_liftCalcTerm(6.5656),
	b_1_momentCalcTerm(9.0527),
	crossSectionalArea(0.0)
{
}

// ** An important note on velocity nomenclature **
// airVelocityBodyFrame is velocity of vehicle relative to air
// velocityBodyFrame is velocity of vehicle relative to its current position (or just inertial frame velocity rotated into body frame)

void Body::initialize(double airDensity, double CGcenterLinePosition, double radius) {
	this->airDensity = airDensity;
	this->CGcenterLinePosition = CGcenterLinePosition;
	this->radius = radius;
	this->dragCoefficient = dragCoefficient;
	this->a_1_liftCalcTerm = a_1_liftCalcTerm;
	this->a_2_liftCalcTerm = a_2_liftCalcTerm;                            
	this->crossSectionalArea = 3.14159265 * radius * radius;
}

double Body::dynamicPressure(array<double, 3> airVelocityBodyFrame) {
	double velocityMagnitude = tools::vectorMagnitude(airVelocityBodyFrame);
	return 0.5 * airDensity * velocityMagnitude * velocityMagnitude;
}

void Body::calculateBodyAOA(array<double, 3> airVelocityBodyFrame) {
	// Calculate angle of attack of body using velocity vector in body frame. The if statement is necessary to avoid weirdness if the rocket is flying backwards
	/*double airSpeed = tools::vectorMagnitude(airVelocityBodyFrame);
	if (airSpeed > 1e-12) {
		if (airVelocityBodyFrame[0] > 0) {
			bodyAOA = std::acos(airVelocityBodyFrame[0] / airSpeed);
		}
		else {
			bodyAOA = -std::acos(-airVelocityBodyFrame[0] / airSpeed);
		}
	} 
	else {
		bodyAOA = 0;
	}*/

	double lateralAirSpeed = std::sqrt(airVelocityBodyFrame[1] * airVelocityBodyFrame[1] + airVelocityBodyFrame[2] * airVelocityBodyFrame[2]);
	bodyAOA = atan2(lateralAirSpeed, -airVelocityBodyFrame[0]);
}

double Body::CPcenterLinePosition(array<double, 3> velocityBodyFrame) {
	// Lift is calculated using velocity of air relative to body
	array<double, 3> airVelocityBodyFrame = tools::multVectbyConstant(velocityBodyFrame, -1.0); 

	// Calculate center of pressure location using data of NACA RM L57F25. Audit maybe called for here
	calculateBodyAOA(airVelocityBodyFrame);

	double bodyLength = 2 * radius * 10.94; // Fineness ratio of 10.94, per NACA RM L57F25 
	/*double numeratorTerm = b_1_momentCalcTerm * bodyAOA * radius * 2;
	double denominatorTerm = a_1_liftCalcTerm * bodyAOA + a_2_liftCalcTerm * bodyAOA * bodyAOA;

	if (bodyAOA <= 1e-12) {
		return 0.43 * bodyLength - (2.0 * radius * b_1_momentCalcTerm / a_1_liftCalcTerm);
	}
	//return 0.43 * bodyLength - (2.0 * radius * b_1_momentCalcTerm / (a_1_liftCalcTerm + a_2_liftCalcTerm * alpha));

	return 0.43 * bodyLength - (numeratorTerm / denominatorTerm);*/

	return bodyLength * 0.35;
}

array<double, 3> Body::forceVector(array<double, 3> velocityBodyFrame) {
	// Uses same method as ACR_Simulation_R1. Audit maybe called for here

	// Lift is calculated using velocity of air relative to body
	array<double, 3> airVelocityBodyFrame = tools::multVectbyConstant(velocityBodyFrame, -1.0); 

	// Calculate angle of attack of body using velocity vector in body frame.
	calculateBodyAOA(airVelocityBodyFrame);

	// Calculate lift coefficient and lift magnitude.
	double liftCoefficient = a_1_liftCalcTerm * bodyAOA + a_2_liftCalcTerm * bodyAOA * bodyAOA;
	double liftMagnitude = dynamicPressure(airVelocityBodyFrame) * crossSectionalArea * liftCoefficient;
	// Calculate drag magnitude
	double dragMagnitude = dynamicPressure(airVelocityBodyFrame) * crossSectionalArea * dragCoefficient;

	// Force Vector Calculations
	if (tools::vectorMagnitude(airVelocityBodyFrame) > 1e-12) { // Make sure magnitude isn't near zero to avoid nan's
		// Lift calculation
		array<double, 3> liftVector;
		// Calculate lift direction. Recall that {1.0, 0.0, 0.0} is the body's heading axis
		array<double, 3> liftDirection = tools::crossProduct({ 1.0, 0.0, 0.0 }, tools::crossProduct(airVelocityBodyFrame, { 1.0, 0.0, 0.0 }));

		// Another layer of nan protection (Yes, this is necessary. Discrete math is weird)
		if (tools::vectorMagnitude(liftDirection) > 1e-12) {
			liftDirection = tools::normalizeVector(liftDirection);
			liftVector = tools::multVectbyConstant(liftDirection, liftMagnitude);
		}
		else {
			liftVector = { 0.0,0.0,0.0 };
		}

		// Drag Calculation
		array<double, 3> dragVector;
		// Assume drag will act in direction of velocity
		array<double, 3> dragDirection = tools::normalizeVector(airVelocityBodyFrame);
		dragVector = tools::multVectbyConstant(dragDirection, dragMagnitude);

		// Account for drag
		return tools::addVectors(liftVector, dragVector); // Comment to disable drag
		// Don't account for drag
		return liftVector;
	}
	else {
		return { 0.0, 0.0, 0.0 };
	}
}

array<double, 3> Body::momentVector(array<double, 3> velocityBodyFrame) {
	auto lift = forceVector(velocityBodyFrame);
	double momentArm = CGcenterLinePosition - CPcenterLinePosition(velocityBodyFrame);

	/*std::cout << "Body CP: " << CPcenterLinePosition(velocityBodyFrame) << std::endl;
	std::cout << "Body CG: " << CGcenterLinePosition << std::endl;*/

	double bruh = CPcenterLinePosition(velocityBodyFrame);
	

	array<double, 3> momentArmVector = { momentArm, 0.0, 0.0 }; 

	auto moment = tools::crossProduct(momentArmVector, lift);

	// DEBUG

	/*std::cout << "m_arm: " << momentArm << std::endl;

	std::cout << "Body CP: " << bruh << std::endl;
	std::cout << "Body AOA: " << bodyAOA << std::endl;

	std::cout << "Body Force: " << lift[0] << ", ";
	std::cout << lift[1] << ", ";
	std::cout << lift[2] << "\n";

	std::cout << "Body Moment: " << moment[0] << ", ";
	std::cout << moment[1] << ", ";
	std::cout << moment[2] << "\n";*/

	return moment;
}
