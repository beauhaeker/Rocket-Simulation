#include "Fins.h"

// All defined in m-k-s units, x axis is longitudinal axis, y axis is lateral axis

Fins::Fins() :
	airDensity(1.225),
	// Cl/alpha of NACA 0012
	liftDerivative_InfiniteSpan(5.8),

	// Fin planform geometry, initialized in initialize() function
	centerLinePosition(0.0),
	rootChordLength(0.0),
	tipChordLength(0.0),
	span(0.0),
	sweepLength(0.0),
	bodyRadius(0.0),
	CGcenterLinePosition(0.0),

	// Number of integration points for fin lift and moment calculation
	finIntegrationPoints(10),

	// Fin angle of attack without accounting for velocity vector direction 
	fin1CantAngle(0.0),
	fin2CantAngle(0.0),
	fin3CantAngle(0.0),
	fin4CantAngle(0.0),

	// See "Reference Frames - R2" for definitions of fin coordinate systems. 
	// All fins share same X axis , which is aligned with longitudinal axis of rocket and points away from nose tip
	finX{ -1.0, 0.0, 0.0 },

	// Fin 1 Coordinate System 
	fin1Y{ 0.0, 0.0, 1.0 },
	fin1Z{ 0.0, 1.0, 0.0 },
	// Fin 2 Coordinate System
	fin2Y{ 0.0, -1.0, 0.0 },
	fin2Z{ 0.0, 0.0, 1.0 },
	// Fin 3 Coordinate System
	fin3Y{ 0.0, 0.0, -1.0 },
	fin3Z{ 0.0, -1.0, 0.0 },
	// Fin 4 Coordinate System
	fin4Y{ 0.0, 1.0, 0.0 },
	fin4Z{ 0.0, 0.0, -1.0 },

	// Parameters for Diederich's formula, initialized in initialize() function
	singleFInArea(0.0),
	aspectRatio(0.0),
	sweepAngle(0.0),
	planformCorrelationParameter(0.0),
	bodyInterferenceFactor(0.0),
	liftDerivative_FiniteSpan(0.0),

	// Center of pressure in fin's local coordinate system, initialized in initialize() function
	fin1CenterOfPressure{ 0.0, 0.0, 0.0 },
	fin2CenterOfPressure{ 0.0, 0.0, 0.0 },
	fin3CenterOfPressure{ 0.0, 0.0, 0.0 },
	fin4CenterOfPressure{ 0.0, 0.0, 0.0 },
	localCenterOfPressure{ 0.0, 0.0, 0.0 },

	// Each fin's lift vector in body frame
	fin1LiftVector{ 0.0, 0.0, 0.0 },
	fin2LiftVector{ 0.0, 0.0, 0.0 },
	fin3LiftVector{ 0.0, 0.0, 0.0 },
	fin4LiftVector{ 0.0, 0.0, 0.0 },


	// Each fin's moment vector about CG in body frame
	fin1MomentVector{ 0.0, 0.0, 0.0 },
	fin2MomentVector{ 0.0, 0.0, 0.0 },
	fin3MomentVector{ 0.0, 0.0, 0.0 },
	fin4MomentVector{ 0.0, 0.0, 0.0 }
{
}

// ** An important note on velocity nomenclature **
// airVelocityBodyFrame is velocity of vehicle relative to air
// velocityBodyFrame is velocity of vehicle relative to its current position (or just inertial frame velocity rotated into body frame)

void Fins::initialize(double airDensity, double centerLinePosition, double CGcenterLinePosition, double rootChordLength, double tipChordLength, double span, double sweepLength, double bodyRadius) {
	this->airDensity = airDensity;
	this->centerLinePosition = centerLinePosition;
	this->CGcenterLinePosition = CGcenterLinePosition;
	this->rootChordLength = rootChordLength;
	this->tipChordLength = tipChordLength;
	this->span = span;
	this->sweepLength = sweepLength;
	this->bodyRadius = bodyRadius;
	this->CGcenterLinePosition = CGcenterLinePosition; 

	// Calculate parameters for Diederich's formula
	singleFInArea = 0.5 * (rootChordLength + tipChordLength) * span;
	aspectRatio = 2 * span * span / singleFInArea;
	sweepAngle = atan((sweepLength - (rootChordLength - tipChordLength) / 2) / span);
	planformCorrelationParameter = 2 * 3.14159265 * aspectRatio / (liftDerivative_InfiniteSpan * cos(sweepAngle));
	bodyInterferenceFactor = 1 + (bodyRadius / (bodyRadius + span));

	// Calculate finite span lift derivative using Diederich's formula
	liftDerivative_FiniteSpan = planformCorrelationParameter * liftDerivative_InfiniteSpan * cos(sweepAngle); // Numerator term
	liftDerivative_FiniteSpan /= 2 + planformCorrelationParameter * sqrt(1 + 4 / (planformCorrelationParameter * planformCorrelationParameter)); // Denominator term)

	// Account for body-fin interference
	liftDerivative_FiniteSpan *= bodyInterferenceFactor;

	std::cout << "Fin Lift Derivative: " << liftDerivative_FiniteSpan << std::endl;
}

double Fins::dynamicPressure(array<double, 3> airVelocityBodyFrame) {
	double velocityMagnitude = tools::vectorMagnitude(airVelocityBodyFrame);
	return 0.5 * airDensity * velocityMagnitude * velocityMagnitude;
}

array<double, 6> Fins::singleFinForceMoment(array<double, 3> velocityBodyFrame, double finCantAngle, array<double, 3> omega, array<double, 3> finY, array<double, 3> finZ) {
	// See "Fin Lift/Moment Calculation" for details and nomenclature
	array<double, 3> liftVector{ 0.0, 0.0, 0.0 };
	array<double, 3> momentVector{ 0.0, 0.0, 0.0 };

	for (int i = 0; i < finIntegrationPoints; i++) {
		// Step 1: Calculate spanwise location of panel
		double z_i = (span * i / finIntegrationPoints) + (0.5 * span / finIntegrationPoints);

		// Step 2: Calculate local chord length of panel
		double c_i = rootChordLength - (rootChordLength - tipChordLength) * (z_i / span);

		// Step 3: Calculate local center of pressure of panel relative to leading edge of root chord
		double dx_cp = (sweepLength * z_i / span) + (c_i / 4);

		// Step 4: Calculate vector from center of gravity to panel center of pressure in body frame
		double axialDistance_CG_to_cp = centerLinePosition + dx_cp - CGcenterLinePosition;
		double lateralDistance_CG_to_cp = z_i + bodyRadius;
		array<double, 3> r_i = tools::addVectors(tools::multVectbyConstant(finX, axialDistance_CG_to_cp), tools::multVectbyConstant(finZ, lateralDistance_CG_to_cp)); // Actual equation seen in reference

		// Step 5: Calculate relative velocity of air to panel in body frame, accounting for both translational and rotational velocity of rocket
		array<double, 3> v_f = tools::addVectors(velocityBodyFrame, tools::crossProduct(omega, r_i));
		v_f = tools::multVectbyConstant(v_f, -1); // Relative velocity of air to panel is opposite of velocity of panel relative to air

		// If panel's relative velocity is effectively zero, skip this panel to avoid 0/0
		double v_f_mag = tools::vectorMagnitude(v_f);
		if (v_f_mag < 1e-12) {
			continue;
		}

		// Step 6: Calculate components of relative velocity in fin's local coordinate system
		double v_fx = tools::dotProduct(v_f, finX);
		double v_fy = tools::dotProduct(v_f, finY);

		// Step 7 : Calculate angle of attack of panel accounting for velocity and fin cant angle
		double alpha_i = atan2(v_fy , v_fx) - finCantAngle;

		// Step 8: Add to lift summation 
		double liftMagnitude = liftDerivative_FiniteSpan * dynamicPressure(velocityBodyFrame) * alpha_i * c_i * span / finIntegrationPoints;
		array<double, 3> lift_i = tools::multVectbyConstant(finY, liftMagnitude);
		liftVector = tools::addVectors(liftVector, lift_i);

		// Step 9: Add to moment summation
		momentVector = tools::addVectors(momentVector, tools::crossProduct(r_i, lift_i));

	}
	// Return lift in first 3 elements and moment in last 3 elements of output array
	return { liftVector[0], liftVector[1], liftVector[2], momentVector[0], momentVector[1], momentVector[2] };
}

array<double, 3> Fins::totalFinForce(array<double, 3> velocityBodyFrame, array<double, 3> omega) {
	// Calculate each fin's lift and moment
	auto fin1ForceMoment = singleFinForceMoment(velocityBodyFrame, fin1CantAngle, omega, fin1Y, fin1Z);
	auto fin2ForceMoment = singleFinForceMoment(velocityBodyFrame, fin2CantAngle, omega, fin2Y, fin2Z);
	auto fin3ForceMoment = singleFinForceMoment(velocityBodyFrame, fin3CantAngle, omega, fin3Y, fin3Z);
	auto fin4ForceMoment = singleFinForceMoment(velocityBodyFrame, fin4CantAngle, omega, fin4Y, fin4Z);
	// Summate lift vectors 
	return { fin1ForceMoment[0] + fin2ForceMoment[0] + fin3ForceMoment[0] + fin4ForceMoment[0],
			 fin1ForceMoment[1] + fin2ForceMoment[1] + fin3ForceMoment[1] + fin4ForceMoment[1],
			 fin1ForceMoment[2] + fin2ForceMoment[2] + fin3ForceMoment[2] + fin4ForceMoment[2] };
}

array<double, 3> Fins::totalFinMoment(array<double, 3> velocityBodyFrame, array<double, 3> omega) {
	// Calculate each fin's lift and moment
	auto fin1ForceMoment = singleFinForceMoment(velocityBodyFrame, fin1CantAngle, omega, fin1Y, fin1Z);
	auto fin2ForceMoment = singleFinForceMoment(velocityBodyFrame, fin2CantAngle, omega, fin2Y, fin2Z);
	auto fin3ForceMoment = singleFinForceMoment(velocityBodyFrame, fin3CantAngle, omega, fin3Y, fin3Z);
	auto fin4ForceMoment = singleFinForceMoment(velocityBodyFrame, fin4CantAngle, omega, fin4Y, fin4Z);
	// Summate moment vectors
	return { fin1ForceMoment[3] + fin2ForceMoment[3] + fin3ForceMoment[3] + fin4ForceMoment[3],
			 fin1ForceMoment[4] + fin2ForceMoment[4] + fin3ForceMoment[4] + fin4ForceMoment[4],
			 fin1ForceMoment[5] + fin2ForceMoment[5] + fin3ForceMoment[5] + fin4ForceMoment[5] };
}
