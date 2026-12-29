#include "NavEmulator.h"

NavEmulator::NavEmulator() :
	// Used to maintain update rate
	ahrs_updateRateHz(200),
	dt_update(0.0),

	// Used to emulate sensor inaccuracy
	// These are the inverses of the calibraiton matrices. m_meas = A^-1 * m_real + bias
	magMeasurementTransform{ {
		{1.013, -0.004, -0.008},
		{-0.004, 0.997, -0.005},
		{-0.008, -0.005, 1.018}
		} },
	gyroMeasurementTransform{ {
		{0.99, 0.0004, 0.0002},
		{0.004, 0.99, 0.0005},
		{0.0002, 0.0005, 1.0003}
		} },


	// Bias vectors
	magBias{-10.15, -28.43, -27.29},
	gyroBias{0.00, 0.00, 0.00},

	// Used to emulate sensor noise
	accelRMSNoise(0.018),
	gyroRMSNoise(0.013),
	magRMSNoise(0.032),

	// Magnetic field parameters used to provide realistic measurements to MEKF
	magDipAngle_deg(-26.0),
	magFieldIntensity_uT(46.0),
	expectedMag({ 1.0, 0.0, 0.0 }), // Properly initialized to match dip angle and intensity in NavEmulator::initialize

	// Pitch yaw roll angles from MEKF using ZYX rotation convention
	pitch(0.0),
	yaw(0.0),
	roll(0.0),

	// Inertial frame position and velocity
	position{ 0.0, 0.0, 0.0 },
	velocity{ 0.0, 0.0, 0.0 },

	// Orientation quaternion
	orientationQuat{ 1.0, 0.0, 0.0, 0.0 },

	// Emulated sensor measurements
	accelRaw{ 0.0, 0.0, 0.0 },
	gyroRaw{ 0.0, 0.0, 0.0 },
	magRaw{ 0.0, 0.0, 0.0 },

	// Used to maintain update rate
	ahrs_lastUpdateTime(0.0),
	ahrs_updateInterval(0.0)
{
}

void simpleArray(std::array<double, 3> inputArray, float simpleArray[3]) {
	for (int i = 0; i < 3; i++) {
		simpleArray[i] = inputArray[i];
	}
}

void stdArray(float inputArray[3], std::array<double, 3>& stdArray) {
	for (int i = 0; i < 3; i++) {
		stdArray[i] = inputArray[i];

		//std::cout << inputArray[i] << ", " << stdArray[i] << std::endl;
	}
}

void rotMatrixI2B(float q[4], float matrix[3][3]) {
	matrix[0][0] = 2 * q[0] * q[0] + 2 * q[1] * q[1] - 1;
	matrix[0][1] = 2 * q[1] * q[2] + 2 * q[0] * q[3];
	matrix[0][2] = 2 * q[1] * q[3] - 2 * q[0] * q[2];
	matrix[1][0] = 2 * q[1] * q[2] - 2 * q[0] * q[3];
	matrix[1][1] = 2 * q[0] * q[0] + 2 * q[2] * q[2] - 1;
	matrix[1][2] = 2 * q[2] * q[3] + 2 * q[0] * q[1];
	matrix[2][0] = 2 * q[1] * q[3] + 2 * q[0] * q[2];
	matrix[2][1] = 2 * q[2] * q[3] - 2 * q[0] * q[1];
	matrix[2][2] = 2 * q[0] * q[0] + 2 * q[3] * q[3] - 1;
}

void rotMatrixB2I(const float q[4], float C[3][3]) {
	// This is just transpose of your I->B matrix

	C[0][0] = 2.0f * q[0] * q[0] + 2.0f * q[1] * q[1] - 1.0f;
	C[1][0] = 2.0f * q[1] * q[2] + 2.0f * q[0] * q[3];
	C[2][0] = 2.0f * q[1] * q[3] - 2.0f * q[0] * q[2];

	C[0][1] = 2.0f * q[1] * q[2] - 2.0f * q[0] * q[3];
	C[1][1] = 2.0f * q[0] * q[0] + 2.0f * q[2] * q[2] - 1.0f;
	C[2][1] = 2.0f * q[2] * q[3] + 2.0f * q[0] * q[1];

	C[0][2] = 2.0f * q[1] * q[3] + 2.0f * q[0] * q[2];
	C[1][2] = 2.0f * q[2] * q[3] - 2.0f * q[0] * q[1];
	C[2][2] = 2.0f * q[0] * q[0] + 2.0f * q[3] * q[3] - 1.0f;
}

void rotateVectorB2I(const float vectorIn[3], float vectorOut[3], const float quat[4]) {
	float C_B2I[3][3];
	rotMatrixB2I(quat, C_B2I);

	for (int i = 0; i < 3; i++) {
		vectorOut[i] = 0.0f;
		for (int j = 0; j < 3; j++) {
			vectorOut[i] += C_B2I[i][j] * vectorIn[j];
		}
	}
}

void rotateVectorI2B(const float vectorIn[3], float vectorOut[3], float quat[4]) {
	float C_I2B[3][3];
	rotMatrixI2B(quat, C_I2B);

	for (int i = 0; i < 3; i++) {
		vectorOut[i] = 0.0f;
		for (int j = 0; j < 3; j++) {
			vectorOut[i] += C_I2B[i][j] * vectorIn[j];
		}
	}
}

void inertialAccelFromBodyAccel(const float accelMeas[3], float accelInertial[3], const float quat[4]) {
	// Gravity vector in inertial frame
	const float g_inertial[3] = { 0.0f, 0.0f, 9.81f };

	// Rotate acceleration vector to inertial frame
	float accelRAW_Inertial[3];
	rotateVectorB2I(accelMeas, accelRAW_Inertial, quat);

	// Subtract gravity from measured acceleration
	for (int i = 0; i < 3; i++) {
		accelInertial[i] = accelRAW_Inertial[i] - g_inertial[i];
	}
}

void integrateTranslation(float position[3], float velocity[3], const float acceleration[3], float dt) {
	float v_prev[3];
	for (int i = 0; i < 3; i++) {
		v_prev[i] = velocity[i];
		velocity[i] += acceleration[i] * dt;
		position[i] += (v_prev[i] * dt) + (0.5f * acceleration[i] * dt * dt);
	}
}

void normalizeVector(float vector[3]) {
	double mag = std::sqrt(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
	for (int i = 0; i < 3; i++) {
		vector[i] /= mag;
	}
}

void NavEmulator::calculateEulers() {
	float eulers[3];
	ahrs.quat2euler_zyx(orientationQuat, eulers);

	roll = eulers[0];
	pitch = eulers[1];
	yaw = eulers[2];
}

void NavEmulator::initializeSensors() {
	accelNoiseDist = std::normal_distribution<float>(0.0, accelRMSNoise);
	gyroNoiseDist = std::normal_distribution<float>(0.0, gyroRMSNoise);
	magNoiseDist = std::normal_distribution<float>(0.0, magRMSNoise);
}

void NavEmulator::readIMU_Mag(Rocket rocket) {
	// Get simQuaternion in compatible data type
	float simQuaternion[4];
	for (int i = 0; i < 4; i++) {
		simQuaternion[i] = rocket.quaternion[i];
	}
	float accelTemp[3];
	simpleArray(rocket.accelerationInertialFrame, accelTemp); // Fetch rocket's inertial frame acceleration into compatible data type
	accelTemp[2] += 9.81; // Add gravitational reaction force to rocket's absolute acceleration to produce IMU measurement
	rotateVectorI2B(accelTemp, accelRaw, simQuaternion);

	// Gyro measurement transformed by it's transform matrix and shifted by its bias
	auto gyroMeasurement = tools::matrixMult_3x3(gyroMeasurementTransform, rocket.omegaBodyFrame);
	gyroMeasurement = tools::addVectors(gyroMeasurement, gyroBias);
	// Store gyroMeasurement in MEKF compatible data type
	simpleArray(gyroMeasurement, gyroRaw);

	// Create ideal mag vector (Based on dip angle and intensity)
	auto bodyFrameMagArray = tools::rotateVector_I2B(rocket.quaternion, expectedMag);
	// Transform and add bias
	bodyFrameMagArray = tools::matrixMult_3x3(magMeasurementTransform, bodyFrameMagArray);
	bodyFrameMagArray = tools::addVectors(bodyFrameMagArray, magBias);
	// Store bodyFrameMagArray in MEKF compatible data type
	simpleArray(bodyFrameMagArray, magRaw);

	// Add sensor noise
	for (int i = 0; i < 3; i++) {
		accelRaw[i] += accelNoiseDist(rng);
		gyroRaw[i] += gyroNoiseDist(rng);
		magRaw[i] += magNoiseDist(rng);
	}
}

void NavEmulator::initalize(Rocket rocket) {
	// Initialize expected magnetic field vector
	double dipAngleRad = magDipAngle_deg / 57.29578;
	expectedMag[0] = magFieldIntensity_uT * std::cos(dipAngleRad);
	expectedMag[1] = 0.0;
	expectedMag[2] = -1 * magFieldIntensity_uT * std::sin(dipAngleRad);

	// Initalize sensors (Just sets their rms noise)
	initializeSensors();
	readIMU_Mag(rocket);

	ahrs.initializeFilter(accelRaw, magRaw, ahrs.qhat);

	calculateEulers();

	ahrs_updateInterval = 1.0f / static_cast<float>(ahrs_updateRateHz);
	ahrs_lastUpdateTime = 0.0f;
}

void NavEmulator::update(double simulationTime, Rocket rocket) {
	dt_update = simulationTime - ahrs_lastUpdateTime;
	float dt = dt_update;

	if (dt < ahrs_updateInterval) {
		return;
	}

	readIMU_Mag(rocket);

	// Create normalized acceleration vector
	float accelNorm[3];
	accelNorm[0] = accelRaw[0];
	accelNorm[1] = accelRaw[1];
	accelNorm[2] = accelRaw[2];
	normalizeVector(accelNorm);

	// Update state estimation
	ahrs.kalmanUpdate(accelNorm, gyroRaw, magRaw, dt);

	// Get orientation
	ahrs.getQuaternion(orientationQuat);
	calculateEulers();

	float accelInertial[3];
	inertialAccelFromBodyAccel(accelRaw, accelInertial, orientationQuat);
	// Integrate to get velocity and position
	integrateTranslation(position, velocity, accelInertial, dt);

	ahrs_lastUpdateTime = simulationTime;
}

std::array<double, 3> NavEmulator::positionArray() {
	std::array<double, 3> posArray = { 0.0 };
	stdArray(position, posArray);
	return posArray;
}

std::array<double, 3> NavEmulator::velocityArray() {
	std::array<double, 3> velArray = { 0.0 };
	stdArray(velocity, velArray);
	return velArray;
}

std::array<double, 4> NavEmulator::orientationQuatArray() {
	std::array<double, 4> quatArray;
	for (int i = 0; i < 4; i++) {
		quatArray[i] = orientationQuat[i];
	}
	return quatArray;
}

std::array<double, 3> NavEmulator::accelReadingArray() {
	std::array<double, 3> accelArray = { 0.0 };
	stdArray(accelRaw, accelArray);

	return accelArray;
}

std::array<double, 3> NavEmulator::gyroReadingArray() {
	std::array<double, 3> gyroArray = { 0.0 };
	stdArray(gyroRaw, gyroArray);
	return gyroArray;
}

std::array<double, 3> NavEmulator::magReadingArray() {
	std::array<double, 3> magArray = { 0.0 };
	stdArray(magRaw, magArray);
	return magArray;
}