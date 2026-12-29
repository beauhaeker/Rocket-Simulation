#include "Rocket.h"

Rocket::Rocket() :
	// All defined in m-k-s units, x axis is longitudinal axis, y axis is lateral axis

	enableMotor(true),
	enableDrag(true),
	enableGravity(true),

	// Environmental conditions
	airDensity(1.225), // air density at sea level in kg/m^3
	windInertialFrame{ 0.0, 0.0, 0.0 }, // No wind for now, but could be set to nonzero value to simulate wind effects
	windBodyFrame{ 0.0, 0.0, 0.0 },
	initialHeading{ 0.0, 0.0, 1.0 },
	railLength(1.5),

	// Motal vehile mass. Calculated at initilization 
	mass(0.0),
	// Mass moment of inertia matrix. Calculated at initialization and updated with motor burn
	inertiaMatrix{ {
		{0.0, 0.0, 0.0},
		{0.0, 0.0, 0.0},
		{0.0, 0.0, 0.0} } },

		// Vehicle's size and geometry parameters. Initialized here for 3.0 in diameter and 34 in length with fins mounted flush with aft end of body and no motor stickout
	bodyLength(0.8636),
	bodyRadius(0.0394),
	motorStickout(0.0),
	finCenterLinePosition(0.800),

	// Fin geometry parameters. Initialized here for 2.5 in root chord, 1 in tip chord, 2 in span, and strait trailing edge
	finRootChordLength(0.0635),
	finTipChordLength(0.0254),
	finSpan(0.0508),
	finSweepLength(0.0381),

	// Body Reference Frame Forces and Moments
	sumForcesBodyFrame{ 0.0, 0.0, 0.0 },
	sumMomentsBodyFrame{ 0.0, 0.0, 0.0 },
	// Body Frame Kinematics
	velocityBodyFrame{ 0.0, 0.0, 0.0 },
	accelerationBodyFrame{ 0.0, 0.0, 0.0 },
	omegaBodyFrame{ 0.0, 0.0, 0.0 },
	alphaBodyFrame{ 0.0, 0.0, 0.0 },

	// Inertial Reference Frame Forces and Moments
	sumForcesInertialFrame{ 0.0, 0.0, 0.0 },
	sumMomentsInertialFrame{ 0.0, 0.0, 0.0 },
	// Inertial Frame Kinematics
	headingIntertialFrame{ 0.0, 0.0, 0.0 },
	positionInertialFrame{ 0.0, 0.0, 0.0 },
	velocityInertialFrame{ 0.0, 0.0, 0.0 },
	accelerationInertialFrame{ 0.0, 0.0, 0.0 },

	// The all important orientation quaternion, initialized to no rotation
	quaternion{ 1.0, 0.0, 0.0, 0.0 },

	// Euler angles with ZYX rotation convention
	yaw(0.0),
	pitch(0.0),
	roll(0.0),

	// Used in simulateRail
	leftPad(false),
	leftRail(false)
{
}

void Rocket::disableRail() {
	leftRail = true;
	leftPad = true;
}

void Rocket::addPart(double partAxialLocation, double partMass, double part_Ixx, double part_Iyy, double part_Izz) {
	Part newPart(partAxialLocation, partMass, part_Ixx, part_Iyy, part_Izz);
	parts.push_back(newPart);
}	

void Rocket::calculateMass() {
	mass = 0.0;
	for (Part part : parts) {
		mass += part.mass;
	}
	mass += motor.mass_kg();
}

void Rocket::calculateCG() {
	double momentSum = 0.0;
	for (Part part : parts) {
		momentSum += part.mass * part.CGcenterLinePosition;
	}
	double motorCGLocation = bodyLength + motorStickout -  motor.length / 2; // Assume motor CG is at its geometric center
	momentSum += motor.mass_kg() * motorCGLocation;

	const double EPS = 1e-12;
	if (mass <= EPS) {
		std::cerr << "Warning: calculateCG called with non-positive mass. CG set to 0.\n";
		CGcenterLinePosition = 0.0;
		return;
	}

	CGcenterLinePosition = momentSum / mass;
}

void Rocket::calculateInertiaMatrix() {
	// Parallel axis theorem to calculate inertia matrix about rocket CG
	inertiaMatrix[0][0] = 0.0;
	inertiaMatrix[1][1] = 0.0;
	inertiaMatrix[2][2] = 0.0;
	for (Part part : parts) {
		double distanceToCG = part.CGcenterLinePosition - CGcenterLinePosition;
		inertiaMatrix[0][0] += part.I_xx;
		inertiaMatrix[1][1] += part.I_yy + part.mass * distanceToCG * distanceToCG;
		inertiaMatrix[2][2] += part.I_zz + part.mass * distanceToCG * distanceToCG;
	}
	double motorDistanceToCG = bodyLength + motorStickout -  motor.length / 2 - CGcenterLinePosition; // Assume motor CG is at its geometric center
	inertiaMatrix[0][0] += motor.radialInertia();
	inertiaMatrix[1][1] += motor.longitudinalInertia() + motor.mass_kg() * motorDistanceToCG * motorDistanceToCG;
	inertiaMatrix[2][2] += motor.longitudinalInertia() + motor.mass_kg() * motorDistanceToCG * motorDistanceToCG;
}

void Rocket::initialize() {
	fins.initialize(airDensity, finCenterLinePosition, CGcenterLinePosition, finRootChordLength, finTipChordLength, finSpan, finSweepLength, bodyRadius);
	body.initialize(airDensity, CGcenterLinePosition, bodyRadius);
	motor.initialize("AT_G64_ThrustCurve.csv");

	calculateMass();
	calculateCG();
	calculateInertiaMatrix();

	setHeading(initialHeading);
	calculateEulers();

	auto inverseInertiaMatrixBruh = tools::inverseMatrix(inertiaMatrix);

	std::cout << "Mass: " << mass << std::endl; 
	std::cout << "CG Loc: " << CGcenterLinePosition << std::endl;
	std::cout << "Body Cross Section: " << body.crossSectionalArea << "\n\n";

	// Debug
	std::cout << "Inertia Matrix: \n";
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			std::cout << inertiaMatrix[i][j] << ", ";
		}
		std::cout << std::endl;
	}
	std::cout << std::endl;
	std::cout << "And it's inversion: \n";
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			std::cout << inverseInertiaMatrixBruh[i][j] << ", ";
		}
		std::cout << std::endl;
	}
	std::cout << std::endl;

	fin1Actuator.setPosition(0.0);
	fin2Actuator.setPosition(0.0);
	fin3Actuator.setPosition(0.0);
	fin4Actuator.setPosition(0.0);

	fins.fin1CantAngle = fin1Actuator.getPosition();
	fins.fin2CantAngle = fin2Actuator.getPosition();
	fins.fin3CantAngle = fin3Actuator.getPosition();
	fins.fin4CantAngle = fin4Actuator.getPosition();

	if (!enableDrag) {
		body.dragCoefficient = 0.0;
		std::cout << "Air resistance (drag) neglected!\n\n";
	}
	if (!enableGravity) {
		std::cout << "Gravity turned off!\n\n";
	}
	if (!enableMotor) {
		std::cout << "Motor disabled!\n\n";
	}

	leftPad = false;
}

void Rocket::setHeading(array<double, 3> heading) {
	// Method 1 (Fucking sucks)
	/*headingIntertialFrame = heading;
	quaternion = tools::relateVectorsToQuaternion({ 1.0, 0.0, 0.0 }, heading);
	quaternion = tools::normalizeQuaternion(quaternion);*/

	// Method 2 (Maybe okay? idk)
	/*using namespace tools;

	// Normalize heading (this will be body X in inertial frame)
	auto x_b = normalizeVector(heading);

	// Choose a global "up" reference (inertial Z axis)
	std::array<double, 3> up_ref{ 0.0, 0.0, 1.0 };

	// If heading is nearly parallel to up_ref, switch reference
	if (std::abs(dotProduct(x_b, up_ref)) > 0.999) {
		up_ref = { 0.0, 1.0, 0.0 }; // fallback
	}

	// Construct body Y (right direction)
	auto y_b = normalizeVector(crossProduct(up_ref, x_b));

	// Construct body Z (completes right-handed frame)
	auto z_b = crossProduct(x_b, y_b);

	// Build rotation matrix (columns = body axes expressed in inertial frame)
	double R[3][3] = {
		{x_b[0], y_b[0], z_b[0]},
		{x_b[1], y_b[1], z_b[1]},
		{x_b[2], y_b[2], z_b[2]}
	};

	// Convert rotation matrix to quaternion (scalar-first)
	double trace = R[0][0] + R[1][1] + R[2][2];
	std::array<double, 4> q;

	if (trace > 0.0) {
		double s = std::sqrt(trace + 1.0) * 2.0;
		q[0] = 0.25 * s;
		q[1] = (R[2][1] - R[1][2]) / s;
		q[2] = (R[0][2] - R[2][0]) / s;
		q[3] = (R[1][0] - R[0][1]) / s;
	}
	else if ((R[0][0] > R[1][1]) && (R[0][0] > R[2][2])) {
		double s = std::sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2.0;
		q[0] = (R[2][1] - R[1][2]) / s;
		q[1] = 0.25 * s;
		q[2] = (R[0][1] + R[1][0]) / s;
		q[3] = (R[0][2] + R[2][0]) / s;
	}
	else if (R[1][1] > R[2][2]) {
		double s = std::sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2.0;
		q[0] = (R[0][2] - R[2][0]) / s;
		q[1] = (R[0][1] + R[1][0]) / s;
		q[2] = 0.25 * s;
		q[3] = (R[1][2] + R[2][1]) / s;
	}
	else {
		double s = std::sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2.0;
		q[0] = (R[1][0] - R[0][1]) / s;
		q[1] = (R[0][2] + R[2][0]) / s;
		q[2] = (R[1][2] + R[2][1]) / s;
		q[3] = 0.25 * s;
	}

	quaternion = normalizeQuaternion(q);
	headingIntertialFrame = x_b;*/

	// Method 3 (Fine for headings with +x, but applies 180 deg roll for -x headings(No clue what +/-y behavior is)
	auto h = tools::normalizeVector(heading);

	// Horizontal magnitude of heading projection
	double horiz = std::sqrt(h[0] * h[0] + h[1] * h[1]);

	// For ZYX convention, body x-axis in inertial frame is:
	// x_b^I = { cos(yaw)*cos(pitch), sin(yaw)*cos(pitch), -sin(pitch) }
	//
	// So invert that:
	double newYaw;
	if (horiz > 1e-10) {
		newYaw = std::atan2(h[1], h[0]);
	}
	else {
		// Heading is vertical, yaw is undefined.
		// Keep previous yaw for continuity.
		newYaw = yaw;
	}

	double newPitch = std::atan2(-h[2], horiz);
	double newRoll = 0.0;

	quaternion = tools::quaternionFromZYXEulers(newYaw, newPitch, newRoll);
	quaternion = tools::normalizeQuaternion(quaternion);

	headingIntertialFrame = h;

	// Optional: keep the stored display angles synchronized immediately
	yaw = newYaw;
	pitch = newPitch;
	roll = newRoll;
}	

void Rocket::calculateSumForcesAndMoments() {
	// Calculate gravity in body frame
	array<double, 3> gravityBodyFrame = tools::rotateVector_I2B(quaternion, { 0.0, 0.0, -9.81 });
	array<double, 3> gravityForceBodyFrame = tools::multVectbyConstant(gravityBodyFrame, mass);

	// Calculate velocity relative to air in body frame
	array<double, 3> windBodyFrame = tools::rotateVector_I2B(quaternion, windInertialFrame);
	array<double, 3> velocityMinusWindBodyFrame = tools::addVectors(velocityBodyFrame, tools::multVectbyConstant(windBodyFrame, -1));

	// Calculate forces and moments from each component
	array<double, 3> motorThrustVector{ motor.thrust, 0.0, 0.0 };
	array<double, 3> finForce = fins.totalFinForce(velocityMinusWindBodyFrame, omegaBodyFrame);
	array<double, 3> finMoment = fins.totalFinMoment(velocityMinusWindBodyFrame, omegaBodyFrame);
	array<double, 3> bodyLiftVector = body.forceVector(velocityMinusWindBodyFrame);
	array<double, 3> bodyMomentVector = body.momentVector(velocityMinusWindBodyFrame);

	// If motor has been disabled, jsut multiply the thrust vector by 0
	if (!enableMotor) {
		motorThrustVector = tools::multVectbyConstant(motorThrustVector, 0.0);
	}

	for (int i = 0; i < 3; i++) {
		if (isnan(bodyLiftVector[i])) std::cout << "nan in bodyLiftVector[" << i << "]\n";
		if (isnan(finMoment[i])) std::cout << "nan in finMoment[" << i << "]\n";
		if (isnan(bodyMomentVector[i])) std::cout << "nan in bodyMomentVector[" << i << "]\n";
	}

	// Sum aerodynamic and thrust forces 
	sumForcesBodyFrame = tools::addVectors(motorThrustVector, finForce);
	sumForcesBodyFrame = tools::addVectors(sumForcesBodyFrame, bodyLiftVector);

	// Add gravity to force summation if gravity is enabled
	if (enableGravity) {
		sumForcesBodyFrame = tools::addVectors(sumForcesBodyFrame, gravityForceBodyFrame);
	}

	// Sum fin and body moments
	sumMomentsBodyFrame = tools::addVectors(finMoment, bodyMomentVector);
}

void Rocket::calculateAccelerations() {
	// Linear acceleration guard: avoid divide-by-zero when mass is zero
	if (mass <= 1e-12) {
		std::cerr << "Warning: calculateAccelerations called with non-positive mass. Linear acceleration set to zero.\n";
		accelerationBodyFrame = { 0.0, 0.0, 0.0 };
		accelerationInertialFrame = { 0.0, 0.0, 0.0 };
	}
	else {
		// Calculate linear acceleration in body frame using Newton's second law
		accelerationBodyFrame = tools::multVectbyConstant(sumForcesBodyFrame, 1.0 / mass);
		accelerationInertialFrame = tools::rotateVector_B2I(quaternion, accelerationBodyFrame);
	}

	array<double, 3> angularMomentumBodyFrame = tools::matrixMult_3x3(inertiaMatrix, omegaBodyFrame);
	
	// Check inverse inertia matrix for nan's
	auto inverseInertiaMatrixBruh = tools::inverseMatrix(inertiaMatrix);
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			if (isnan(inverseInertiaMatrixBruh[i][j])) std::cout << "nan found in inverse of inertia matrix at [" << i << "][" << j << "]\n";
		}
	}

	alphaBodyFrame = tools::matrixMult_3x3(tools::inverseMatrix(inertiaMatrix), tools::addVectors(sumMomentsBodyFrame, tools::multVectbyConstant(tools::crossProduct(omegaBodyFrame, angularMomentumBodyFrame), -1)));
}

void Rocket::calculateEulers() {
	/*auto eulers = tools::zyx_eulersFromQuaternion(quaternion);

	yaw = eulers[0];
	pitch = eulers[1];
	roll = eulers[2];*/

	std::array<double, 3> prevEulers{ yaw, pitch, roll };
	auto eulers = tools::zyx_eulersFromQuaternion(quaternion);

	yaw = eulers[0];
	pitch = eulers[1];
	roll = eulers[2];
}

void Rocket::simulateRail() {
	// Skip all of this if we've already left the rail
	if (leftRail) {
		return;
	}
	// If we haven't left the rail, set all body-frame lateral accelerations to zero
	else {
		accelerationBodyFrame[1] = 0.0;
		accelerationBodyFrame[2] = 0.0;
		accelerationInertialFrame = tools::rotateVector_B2I(quaternion, accelerationBodyFrame); // Rotate into inertial frame since this vector is used in sixDOFTimeStep()
	}
	// If longitiduinal body-frame acceleration is < 0 AND we haven't left the pad, set all accelerations to zero
	if (accelerationBodyFrame[0] <= 0.0 && !leftPad) {
		accelerationInertialFrame = { 0.0, 0.0, 0.0 };
		alphaBodyFrame = { 0.0, 0.0, 0.0 };
	}
	// If body-frame acceleration is positive (thrust exceeds gravity), set leftPad to true
	if (accelerationBodyFrame[0] > 0.0) {
		leftPad = true;
	}
	// Once the rocket has traveled the length of the rail, set leftRail to true and print velocity at rail departure
	double distanceTraveled = tools::vectorMagnitude(positionInertialFrame);
	if (distanceTraveled >= railLength) {
		leftRail = true;
		std::cout << "Left Rail at: " << tools::vectorMagnitude(velocityInertialFrame) << " m/s after travelling " << distanceTraveled << " m\n";
	}
}

void Rocket::update(double timeStep, array<double, 4> commandedFinAngles) {
	// Calculate dynamics
	motor.burn(timeStep);
	calculateSumForcesAndMoments();
	calculateAccelerations();

	// Debug

	for (int i = 0; i < 3; i++) {
		if (std::isnan(sumForcesBodyFrame[i])) std::cout << "Nan in sumForcesBodyFrame[" << i << "]\n";
		if (std::isnan(sumMomentsBodyFrame[i])) std::cout << "Nan in sumMomentsBodyFrame[" << i << "]\n";
		if (std::isnan(positionInertialFrame[i])) std::cout << "Nan in positionInertialFrame[" << i << "]\n";
		if (std::isnan(velocityInertialFrame[i])) std::cout << "Nan in velocityInertialFrame[" << i << "]\n";
		if (std::isnan(accelerationInertialFrame[i])) std::cout << "Nan in accelerationInertialFrame[" << i << "]\n";
		if (std::isnan(omegaBodyFrame[i])) std::cout << "Nan in omegaBodyFrame[" << i << "]\n";
		if (std::isnan(alphaBodyFrame[i])) std::cout << "Nan in alphaBodyFrame[" << i << "]\n";
	}
	for (int i = 0; i < 4; i++) {
		if (std::isnan(quaternion[i])) std::cout << "Nan in quaternion[" << i << "]\n";
	}

	// This updates previously calculated accelerations to constrain movement to rail. This must be done before the sixDOF_timeStep
	simulateRail();

	// Remember previous quaternion before state update. This is used for sign continuitity later on
	auto previousQuaternion = quaternion;
	
	// Perform time step
	array<double, 19> overallState = tools::sixDOF_timeStep(timeStep, positionInertialFrame, velocityInertialFrame, accelerationInertialFrame, quaternion, omegaBodyFrame, alphaBodyFrame);

	// Parse state vector
	positionInertialFrame = { overallState[0], overallState[1], overallState[2] };
	velocityInertialFrame = { overallState[3], overallState[4], overallState[5] };
	accelerationInertialFrame = { overallState[6], overallState[7], overallState[8] };
	quaternion = { overallState[9], overallState[10], overallState[11], overallState[12] };
	omegaBodyFrame = { overallState[13], overallState[14], overallState[15] };
	alphaBodyFrame = { overallState[16], overallState[17], overallState[18] };

	// Maintain quaternion sign
	tools::maintainQuaternionSign(quaternion, previousQuaternion);

	// Normalize quaternion
	quaternion = tools::normalizeQuaternion(quaternion);

	// Calculate Euler Angles
	calculateEulers();

	// Update heading and velocity in body frame for use in aerodynamic calculations in next time step
	headingIntertialFrame = tools::rotateVector_B2I(quaternion, { 1.0, 0.0, 0.0 });
	velocityBodyFrame = tools::rotateVector_I2B(quaternion, velocityInertialFrame);

	// Update fin angles based on commanded angles and actuator dynamics
	fin1Actuator.actuate(commandedFinAngles[0], timeStep);
	fin2Actuator.actuate(commandedFinAngles[1], timeStep);
	fin3Actuator.actuate(commandedFinAngles[2], timeStep);
	fin4Actuator.actuate(commandedFinAngles[3], timeStep);
	fins.fin1CantAngle = fin1Actuator.getPosition();
	fins.fin2CantAngle = fin2Actuator.getPosition();
	fins.fin3CantAngle = fin3Actuator.getPosition();
	fins.fin4CantAngle = fin4Actuator.getPosition();

	// Update mass properties
	calculateMass();
	calculateCG();
	calculateInertiaMatrix();

	// Update mass properties in fin and body objects for their moment calculations
	fins.CGcenterLinePosition = CGcenterLinePosition;
	body.CGcenterLinePosition = CGcenterLinePosition;
}
