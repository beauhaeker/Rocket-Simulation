#ifndef TOOLS_H
#define	TOOLS_H

#include <iostream>
#include <array>
#include <vector>
#include <cmath>
#include <vector>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <algorithm>

namespace tools {
	std::vector<std::vector<double>> extractCSVData(const std::string& fileName);
	void writeStatesToCSV(const std::string& filename, const std::vector<std::array<double, 24>>& data);
	void write7DToCSV(const std::string& filename, const std::vector<std::array<double, 7>>& data);
	void write5DToCSV(const std::string& filename, const std::vector<std::array<double, 5>>& data);
	void write4DToCSV(const std::string& filename, const std::vector<std::array<double, 4>>& data);
	void write3DToCSV(const std::string& filename, const std::vector<std::array<double, 3>>& data);
	void write2DToCSV(const std::string& filename, const std::vector<std::array<double, 2>>& data);
	void write1DToCSV(const std::string& filename, const std::vector<double>& data);
	double interpolateCurve(const std::vector<std::vector<double>>& curveX_Y, double x);
	std::array<double, 4> vectorToQuaternion(std::array<double, 3>& vectorIn);
	std::array<double, 4> quaternionMultiply(const std::array<double, 4>& q1, const std::array<double, 4>& q2);
	void maintainQuaternionSign(std::array<double, 4> quaternion, std::array<double, 4> previousQuaternion);
	std::array<double, 4> relateVectorsToQuaternion(const std::array<double, 3>& fromVector, const std::array<double, 3>& toVector);
	std::array<double, 3> zyx_eulersFromQuaternion(std::array<double, 4> quat);
	std::array<double, 4> quaternionFromZYXEulers(double yaw, double pitch, double roll);
	double wrapAngleNearReference(double angle, double reference);
	double eulerAngleSetError(const std::array<double, 3>& a, const std::array<double, 3>& b);
	std::array<double, 3> zyx_eulersFromQuaternionContinuous(const std::array<double, 4>& quat,const std::array<double, 3>& prevEulers);
	std::array<double, 3> rotateVector_B2I(const std::array<double, 4>& quat, std::array<double, 3> vect);
	std::array<double, 3> rotateVector_I2B(const std::array<double, 4>& quat, std::array<double, 3> vect);
	std::array<double, 3> crossProduct(const std::array<double, 3>& vec1, std::array<double, 3> vec2);
	double dotProduct(const std::array<double, 3>& vec1, const std::array<double, 3>& vec2);
	std::array<std::array<double, 4>, 4> omegaOperator(const std::array<double, 3>& vec);
	std::array<double, 4> matrixMult_4x4(const std::array<std::array<double, 4>, 4>& matrix, const std::array<double, 4>& vectorIn);
	std::array<double, 3> matrixMult_3x3(const std::array<std::array<double, 3>, 3>& matrix, const std::array<double, 3>& vectorIn);
	std::array<std::array<double, 3>, 3> inverseMatrix(const std::array<std::array<double, 3>, 3>& matrix);
	std::array<double, 24> multStatebyConstant(const std::array<double, 24>& state, const double constant);
	std::array<double, 4> multQuatbyConstant(const std::array<double, 4>& quat, const double constant);
	std::array<double, 3> multVectbyConstant(const std::array<double, 3>& vect, const double constant);
	std::array<double, 3> addVectors(const std::array<double, 3>& v1, const std::array<double, 3>& v2);
	double vectorMagnitude(const std::array<double, 3>& vect);
	std::array<double, 4> normalizeQuaternion(const std::array<double, 4>& q);
	std::array<double, 3> normalizeVector(const std::array<double, 3>& vect);
	std::array<double, 3> forcesBF_to_accelIF(const std::array<double, 3> force, const std::array<double, 3> omega, const std::array<double, 3> velocityIF, const double mass, const std::array<double, 4> quaternion);
	std::array<double, 3> momentsBF_to_alphaBF(const std::array<double, 3> moments, const std::array<std::array<double, 3>, 3> I_matrix, const std::array<double, 3> omega);
	std::array<double, 19> stateDerivatives(const std::array<double, 19> state);
	std::array<double, 19> sixDOF_timeStep(
		double time_step,
		std::array<double, 3> position,
		std::array<double, 3> velocity,
		std::array<double, 3> forceSum,
		std::array<double, 4> quaternion,
		std::array<double, 3> ang_vel,
		std::array<double, 3> momentSum);
}


#endif TOOLS_H;