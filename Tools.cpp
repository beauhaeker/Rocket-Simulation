#include "Tools.h"

using std::cout;
using std::cerr;
using std::out_of_range;
using std::endl;
using std::array;
using std::vector;
using std::string;
using std::ifstream;
using std::stringstream;
using std::invalid_argument;

namespace tools {
	vector<vector<double>> extractCSVData(const string& fileName) {
		vector<vector<double>> csvData;

		ifstream file(fileName);
		if (!file.is_open()) {
			cerr << "Error: CSV file not found.\n";
			return csvData; // Return empty on error
		}

		string line;
		while (getline(file, line)) {
			vector<double> row;
			stringstream rowStream(line);
			string cell;

			while (getline(rowStream, cell, ',')) {
				try {
					row.push_back(stod(cell));
				}
				catch (const invalid_argument&) {
					cerr << "Warning: Invalid number found: \"" << cell << "\". Using 0.0.\n";
					row.push_back(0.0);
				}
				catch (const out_of_range&) {
					cerr << "Warning: Number out of range: \"" << cell << "\". Using 0.0.\n";
					row.push_back(0.0);
				}
			}
			csvData.push_back(row);
		}

		file.close();
		return csvData;
	}

	void writeStatesToCSV(const string& filename, const vector<array<double, 24>>& data) {
		std::ofstream file(filename);
		if (!file.is_open()) {
			std::cerr << "Error: could not open file " << filename << std::endl;
			return;
		}

		for (const auto& row : data) {
			for (size_t i = 0; i < row.size(); ++i) {
				file << row[i];
				if (i < row.size() - 1) {
					file << ",";
				}
			}
			file << "\n";
		}

		file.close();
		std::cout << "CSV written to " << filename << std::endl;
	}

	void write7DToCSV(const string& filename, const vector<array<double, 7>>& data) {
		std::ofstream file(filename);
		if (!file.is_open()) {
			std::cerr << "Error: could not open file " << filename << std::endl;
			return;
		}

		for (const auto& row : data) {
			for (size_t i = 0; i < row.size(); ++i) {
				file << row[i];
				if (i < row.size() - 1) {
					file << ",";
				}
			}
			file << "\n";
		}

		file.close();
		std::cout << "CSV written to " << filename << std::endl;
	}

	void write5DToCSV(const string& filename, const vector<array<double, 5>>& data) {
		std::ofstream file(filename);
		if (!file.is_open()) {
			std::cerr << "Error: could not open file " << filename << std::endl;
			return;
		}

		for (const auto& row : data) {
			for (size_t i = 0; i < row.size(); ++i) {
				file << row[i];
				if (i < row.size() - 1) {
					file << ",";
				}
			}
			file << "\n";
		}

		file.close();
		std::cout << "CSV written to " << filename << std::endl;
	}

	void write4DToCSV(const string& filename, const vector<array<double, 4>>& data) {
		std::ofstream file(filename);
		if (!file.is_open()) {
			std::cerr << "Error: could not open file " << filename << std::endl;
			return;
		}

		for (const auto& row : data) {
			for (size_t i = 0; i < row.size(); ++i) {
				file << row[i];
				if (i < row.size() - 1) {
					file << ",";
				}
			}
			file << "\n";
		}

		file.close();
		std::cout << "CSV written to " << filename << std::endl;
	}

	void write3DToCSV(const string& filename, const vector<array<double, 3>>& data) {
		std::ofstream file(filename);
		if (!file.is_open()) {
			std::cerr << "Error: could not open file " << filename << std::endl;
			return;
		}

		for (const auto& row : data) {
			for (size_t i = 0; i < row.size(); ++i) {
				file << row[i];
				if (i < row.size() - 1) {
					file << ",";
				}
			}
			file << "\n";
		}

		file.close();
		std::cout << "CSV written to " << filename << std::endl;
	}

	void write2DToCSV(const string& filename, const vector<array<double, 2>>& data) {
		std::ofstream file(filename);
		if (!file.is_open()) {
			std::cerr << "Error: could not open file " << filename << std::endl;
			return;
		}

		for (const auto& row : data) {
			for (size_t i = 0; i < row.size(); ++i) {
				file << row[i];
				if (i < row.size() - 1) {
					file << ",";
				}
			}
			file << "\n";
		}

		file.close();
		std::cout << "CSV written to " << filename << std::endl;
	}

	void write1DToCSV(const string& filename, const vector<double>& data) {
		std::ofstream file(filename);
		if (!file.is_open()) {
			std::cerr << "Error: could not open file " << filename << std::endl;
			return;
		}

		for (const auto& row : data) {
			file << row;
			file << "\n";
		}

		file.close();
		std::cout << "CSV written to " << filename << std::endl;
	}

	double interpolateCurve(const vector<vector<double>>& curveX_Y, double x) {
		// Clamp to first or last y-value if x is out of range
		if (x <= curveX_Y.front()[0]) {
			return curveX_Y.front()[1];
		}
		if (x >= curveX_Y.back()[0]) {
			return curveX_Y.back()[1];
		}
		size_t i = 0;
		while (i + 1 < curveX_Y.size() && x > curveX_Y[i + 1][0]) {
			i++;
		}

		double x1 = curveX_Y[i][0];
		double x2 = curveX_Y[i + 1][0];
		double y1 = curveX_Y[i][1];
		double y2 = curveX_Y[i + 1][1];

		double y = (y2 - y1) / (x2 - x1) * (x - x1) + y1;
		return y;
	}

	array<double, 4> vectorToQuaternion(array<double, 3>& vectorIn) {
		array<double, 4> quaternionOut{
			0.0, vectorIn[0], vectorIn[1], vectorIn[2]
		};
		return quaternionOut;
	}

	array<double, 4> quaternionMultiply(const array<double, 4>& q1, const array<double, 4>& q2) {
		array<double, 4> result;

		double w1 = q1[0], x1 = q1[1], y1 = q1[2], z1 = q1[3];
		double w2 = q2[0], x2 = q2[1], y2 = q2[2], z2 = q2[3];

		result[0] = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2;  // w
		result[1] = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2;  // x
		result[2] = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2;  // y
		result[3] = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2;  // z

		return result;
	}

	void maintainQuaternionSign(std::array<double, 4> quaternion, std::array<double, 4> previousQuaternion) {
		double quatDot =
			quaternion[0] * previousQuaternion[0] +
			quaternion[1] * previousQuaternion[1] +
			quaternion[2] * previousQuaternion[2] +
			quaternion[3] * previousQuaternion[3];

		if (quatDot < 0.0) {
			quaternion[0] = -quaternion[0];
			quaternion[1] = -quaternion[1];
			quaternion[2] = -quaternion[2];
			quaternion[3] = -quaternion[3];
		}
	}

	array<double, 4> relateVectorsToQuaternion(const array<double, 3>& fromVector, const array<double, 3>& toVector) {
		auto v1 = normalizeVector(fromVector);
		auto v2 = normalizeVector(toVector);

		double dot = v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];
		//dot = std::clamp(dot, -1.0, 1.0);

		// Nearly identical -> identity rotation
		if (dot > 0.999999) {
			return { 1.0, 0.0, 0.0, 0.0 };
		}

		// Nearly opposite -> 180 deg about any axis orthogonal to v1
		if (dot < -0.999999) {
			array<double, 3> basis;
			if (std::abs(v1[0]) < std::abs(v1[1]) && std::abs(v1[0]) < std::abs(v1[2])) {
				basis = { 1.0, 0.0, 0.0 };
			}
			else if (std::abs(v1[1]) < std::abs(v1[2])) {
				basis = { 0.0, 1.0, 0.0 };
			}
			else {
				basis = { 0.0, 0.0, 1.0 };
			}

			auto axis = crossProduct(v1, basis);
			axis = normalizeVector(axis);          // <-- important!
			return { 0.0, axis[0], axis[1], axis[2] }; // 180 deg => w=0
		}

		// General case
		auto axis = crossProduct(v1, v2);
		double s = std::sqrt((dot + 1.0) * 2.0);
		double invs = 1.0 / s;

		array<double, 4> q = { 0.5 * s, axis[0] * invs, axis[1] * invs, axis[2] * invs };

		// Optional: normalize q (helps with numeric noise)
		double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
		if (n > 0.0) {
			q[0] /= n; q[1] /= n; q[2] /= n; q[3] /= n;
		}
		return q;
	}

	array<double, 3> zyx_eulersFromQuaternion(array<double, 4> quat) {
		// Ensure normalized quaternion
		quat = normalizeQuaternion(quat);

		// Copy to locals for readability
		double q0 = quat[0];
		double q1 = quat[1];
		double q2 = quat[2];
		double q3 = quat[3];

		if (q0 < 0.0) { q0 = -q0; q1 = -q1; q2 = -q2; q3 = -q3; }

		// ZYX Conversion -------------
		// Compute roll (about x axis)
		double sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
		double cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
		double roll = std::atan2(sinr_cosp, cosr_cosp);

		// Compute pitch (about y axis)
		double sinp = 2.0f * (q0 * q2 - q3 * q1);
		// clamp for asin safety
		if (sinp > 1.0f) sinp = 1.0f;
		if (sinp < -1.0f) sinp = -1.0f;
		double pitch = std::asin(sinp);

		// Compute yaw (about z axis)
		double siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
		double cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
		double yaw = std::atan2(siny_cosp, cosy_cosp);

		return { yaw, pitch, roll };
	}

	std::array<double, 4> tools::quaternionFromZYXEulers(double yaw, double pitch, double roll) {
		double cy = std::cos(0.5 * yaw);
		double sy = std::sin(0.5 * yaw);

		double cp = std::cos(0.5 * pitch);
		double sp = std::sin(0.5 * pitch);

		double cr = std::cos(0.5 * roll);
		double sr = std::sin(0.5 * roll);

		// q = qz(yaw) * qy(pitch) * qx(roll)
		return {
			cr * cp * cy + sr * sp * sy,  // q0
			sr * cp * cy - cr * sp * sy,  // q1
			cr * sp * cy + sr * cp * sy,  // q2
			cr * cp * sy - sr * sp * cy   // q3
		};
	}

	double tools::wrapAngleNearReference(double angle, double reference) {
		constexpr double pi = 3.14159265358979323846;
		constexpr double twoPi = 2.0 * pi;

		while (angle - reference > pi) {
			angle -= twoPi;
		}
		while (angle - reference < -pi) {
			angle += twoPi;
		}
		return angle;
	}

	double tools::eulerAngleSetError(const std::array<double, 3>& a, const std::array<double, 3>& b) {
		double d0 = a[0] - b[0];
		double d1 = a[1] - b[1];
		double d2 = a[2] - b[2];
		return d0 * d0 + d1 * d1 + d2 * d2;
	}

	std::array<double, 3> tools::zyx_eulersFromQuaternionContinuous(const std::array<double, 4>& quat, const std::array<double, 3>& prevEulers) {
		constexpr double pi = 3.14159265358979323846;

		// First valid ZYX solution from your existing extractor
		std::array<double, 3> e1 = zyx_eulersFromQuaternion(quat); // {yaw, pitch, roll}

		// Second equivalent ZYX solution for the same physical attitude
		std::array<double, 3> e2{
			e1[0] + pi,
			pi - e1[1],
			e1[2] + pi
		};

		// Wrap both candidates near the previous Euler angles
		e1[0] = wrapAngleNearReference(e1[0], prevEulers[0]);
		e1[1] = wrapAngleNearReference(e1[1], prevEulers[1]);
		e1[2] = wrapAngleNearReference(e1[2], prevEulers[2]);

		e2[0] = wrapAngleNearReference(e2[0], prevEulers[0]);
		e2[1] = wrapAngleNearReference(e2[1], prevEulers[1]);
		e2[2] = wrapAngleNearReference(e2[2], prevEulers[2]);

		// Choose the representation that changes least from the previous frame
		double err1 = eulerAngleSetError(e1, prevEulers);
		double err2 = eulerAngleSetError(e2, prevEulers);

		std::array<double, 3> chosen = (err1 <= err2) ? e1 : e2;

		// Optional singularity handling:
		// near pitch = +/- pi/2, yaw and roll are not uniquely defined.
		// Hold yaw steady there to suppress large meaningless jumps.
		double pitchDistFromSingularity = std::abs(std::abs(chosen[1]) - 0.5 * pi);
		// Freeze yaw and roll near singularity
		if (pitchDistFromSingularity < 1e-3) {
			chosen[0] = prevEulers[0];
			chosen[2] = prevEulers[2];
		}
		// Blend yaw and roll near singularity
		/*double t = pitchDistFromSingularity / 1e-2;
		if (t < 1.0) {
			chosen[0] = t * chosen[0] + (1.0 - t) * prevEulers[0];
			chosen[2] = t * chosen[2] + (1.0 - t) * prevEulers[2];
		}*/

		return chosen;
	}

	array<double, 3> rotateVector_B2I(const array<double, 4>& quat, array<double, 3> vect) {
		auto pureQuat = vectorToQuaternion(vect);
		array<double, 4> conjugate{quat[0], -quat[1], -quat[2], -quat[3]};
		auto rotation = quaternionMultiply(quaternionMultiply(quat, pureQuat), conjugate);
		array<double, 3> rotatedVector{rotation[1], rotation[2], rotation[3]};
		return rotatedVector;
	}

	array<double, 3> rotateVector_I2B(const array<double, 4>& quat, array<double, 3> vect) {
		auto pureQuat = vectorToQuaternion(vect);
		array<double, 4> conjugate{quat[0], -quat[1], -quat[2], -quat[3]};
		auto rotation = quaternionMultiply(quaternionMultiply(conjugate, pureQuat), quat);
		array<double, 3> rotatedVector{rotation[1], rotation[2], rotation[3]};
		return rotatedVector;
	}

	array<double, 3> crossProduct(const array<double, 3>& vec1, array<double, 3> vec2) {
		double a = vec1[1] * vec2[2] - vec2[1] * vec1[2];
		double b = vec1[0] * vec2[2] - vec2[0] * vec1[2];
		double c = vec1[0] * vec2[1] - vec2[0] * vec1[1];

		array<double, 3> product{a, -b, c};
		return product;
	}

	double dotProduct(const array<double, 3>& vec1, const array<double, 3>& vec2) {
		return vec1[0] * vec2[0] + vec1[1] * vec2[1] + vec1[2] * vec2[2];
	}

	array<array<double, 4>, 4> omegaOperator(const array<double, 3>& vec) {
		array<array < double, 4>, 4> omeg {{
			{{0, -vec[0], -vec[1], -vec[2]}},
			{ {vec[0],       0,  vec[2], -vec[1]} },
			{ {vec[1], -vec[2],       0,  vec[0]} },
			{ {vec[2],  vec[1], -vec[0],       0} }
			}};
		return omeg;
	}

	array<double, 4> matrixMult_4x4(const array<array<double, 4>, 4>& matrix, const array<double, 4>& vectorIn) {
		array<double, 4> vectorOut;
		for (int x = 0; x < 4; x++) {
			double rowSum = 0;
			for (int y = 0; y < 4; y++) {
				rowSum += matrix[x][y] * vectorIn[y];
			}
			vectorOut[x] = rowSum;
		}
		return vectorOut;
	}

	array<double, 3> matrixMult_3x3(const array<array<double, 3>, 3>& matrix, const array<double, 3>& vectorIn) {
		array<double, 3> vectorOut;
		for (int x = 0; x < 3; x++) {
			double rowSum = 0;
			for (int y = 0; y < 3; y++) {
				rowSum += matrix[x][y] * vectorIn[y];
			}
			vectorOut[x] = rowSum;
		}
		return vectorOut;
	}

	array<array<double, 3>, 3> inverseMatrix(const array<array<double, 3>, 3>& matrix) {
		// Calculate determinant
		double det = matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1]) -
			matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0]) +
			matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);

		if (abs(det) < 1e-10) {
			throw std::runtime_error("Matrix is not invertible (determinant is zero)");
		}

		// Cofactor matrix
		array<array<double, 3>, 3> cof;

		cof[0][0] = (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1]);
		cof[0][1] = -(matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0]);
		cof[0][2] = (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);

		cof[1][0] = -(matrix[0][1] * matrix[2][2] - matrix[0][2] * matrix[2][1]);
		cof[1][1] = (matrix[0][0] * matrix[2][2] - matrix[0][2] * matrix[2][0]);
		cof[1][2] = -(matrix[0][0] * matrix[2][1] - matrix[0][1] * matrix[2][0]);

		cof[2][0] = (matrix[0][1] * matrix[1][2] - matrix[0][2] * matrix[1][1]);
		cof[2][1] = -(matrix[0][0] * matrix[1][2] - matrix[0][2] * matrix[1][0]);
		cof[2][2] = (matrix[0][0] * matrix[1][1] - matrix[0][1] * matrix[1][0]);

		// Adjugate = transpose of cofactor matrix
		array<array<double, 3>, 3> adj;
		for (int i = 0; i < 3; ++i) {
			for (int j = 0; j < 3; ++j) {
				adj[i][j] = cof[j][i];
			}
		}

		// Inverse = adj / det
		array<array<double, 3>, 3> inverse;
		for (int i = 0; i < 3; ++i) {
			for (int j = 0; j < 3; ++j) {
				inverse[i][j] = adj[i][j] / det;
			}
		}

		return inverse;
	}

	// CHANGE NOTE* CHANGED ARRAY SIZE FROM 24 TO 19
	array<double, 19> multStatebyConstant(const array<double, 19>& state, const double constant) {
		array<double, 19> scaledState;
		int i = 0;
		for (auto element : state) {
			scaledState[i++] = constant * element;
		}
		return scaledState;
	}
	// CHANGE NOTE* CHANGED ARRAY SIZE FROM 24 TO 19
	array<double, 19> addStates(const array<double, 19>& state1, const array<double, 19>& state2) {
		array<double, 19> sum;
		for (int i = 0; i < 19; i++) {
			sum[i] = state1[i] + state2[i];
		}
		return sum;
	}

	array<double, 4> multQuatbyConstant(const array<double, 4>& quat, const double constant) {
		array<double, 4> outputQuat{0, 0, 0, 0};
		int i = 0;
		for (auto element : quat) {
			outputQuat[i++] = constant * element;
		}
		return outputQuat;
	}

	array<double, 3> multVectbyConstant(const array<double, 3>& vect, const double constant) {
		array<double, 3> outputVect;
		int i = 0;
		for (auto element : vect) {
			outputVect[i++] = element * constant;
		}
		return outputVect;
	}

	array<double, 3> addVectors(const array<double, 3>& v1, const array<double, 3>& v2) {
		array<double, 3> outputVector;
		for (int i = 0; i < 3; i++) {
			outputVector[i] = v1[i] + v2[i];
		}
		return outputVector;
	}

	double vectorMagnitude(const array<double, 3>& vect) {
		return sqrt(vect[0] * vect[0] + vect[1] * vect[1] + vect[2] * vect[2]);
	}

	array<double, 4> normalizeQuaternion(const array<double, 4>& q) {
		double mag = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);

		if (mag <= 1e-12) {
			cout << "Divide by zero attempted in tools::normalizeQuaternion" << endl;
		}

		array<double, 4> outputQuat;
		int i = 0;
		for (auto element : q) {
			outputQuat[i++] = element / mag;
		}
		return outputQuat;
	}

	array<double, 3> normalizeVector(const array<double, 3>& vect) {
		double mag = sqrt(vect[0] * vect[0] + vect[1] * vect[1] + vect[2] * vect[2]);
		// Divide by zero check
		if (mag < 1e-12) {
			std::cout << "Divide by zero attempted in tools::normalizeVector" << endl;
		}
		array<double, 3> outputVect;
		int i = 0;
		for (auto element : vect) {
			outputVect[i++] = element / mag;
		}
		return outputVect;
	}

	array<double, 3> forcesBF_to_accelIF(const array<double, 3> force, const array<double, 3> omega, const array<double, 3> velocityIF, const double mass, const array<double, 4> quaternion) {
		auto velocityBF = rotateVector_I2B(quaternion, velocityIF);
		auto accelBF = multVectbyConstant(force, 1.0 / mass);
		return rotateVector_B2I(quaternion, accelBF);
	}

	array<double, 3> momentsBF_to_alphaBF(const array<double, 3> moments, const array<array<double, 3>, 3> I_matrix, const array<double, 3> omega) {
		auto H = matrixMult_3x3(I_matrix, omega);

		return matrixMult_3x3(inverseMatrix(I_matrix), addVectors(moments, multVectbyConstant(crossProduct(omega, H), -1)));
	}

	array<double, 19> stateDerivatives(const array<double, 19> state) {
		array<double, 4> q{state[9], state[10], state[11], state[12]};
		auto omega = omegaOperator({ state[13],state[14],state[15] });
		auto qdot = multQuatbyConstant(matrixMult_4x4(omega, normalizeQuaternion(q)), 0.5);
		array<double, 19> derivatives{
			state[3], state[4], state[5],
				state[6], state[7], state[8],
				0.0, 0.0, 0.0,
				qdot[0], qdot[1], qdot[2], qdot[3],
				state[16], state[17], state[18],
				0.0, 0.0, 0.0
		};
		return derivatives;
	}

	array<double, 19> sixDOF_timeStep(
		double time_step,
		array<double, 3> position,
		array<double, 3> velocity,
		array<double, 3> acceleration,
		array<double, 4> quaternion,
		array<double, 3> ang_vel,
		array<double, 3> ang_accel) {

		array<double, 19> state{
			position[0], position[1], position[2],
				velocity[0], velocity[1], velocity[2],
				acceleration[0], acceleration[1], acceleration[2],
				quaternion[0], quaternion[1], quaternion[2], quaternion[3],
				ang_vel[0], ang_vel[1], ang_vel[2],
				ang_accel[0], ang_accel[1], ang_accel[2]
		};
		auto k1 = stateDerivatives(state);
		auto k2 = stateDerivatives(addStates(state, multStatebyConstant(k1, time_step / 2.0)));
		auto k3 = stateDerivatives(addStates(state, multStatebyConstant(k2, time_step / 2.0)));
		auto k4 = stateDerivatives(addStates(state, multStatebyConstant(k3, time_step)));

		auto k1_weighted = multStatebyConstant(k1, 1.0 / 6.0);
		auto k2_weighted = multStatebyConstant(k2, 1.0 / 3.0);
		auto k3_weighted = multStatebyConstant(k3, 1.0 / 3.0);
		auto k4_weighted = multStatebyConstant(k4, 1.0 / 6.0);

		auto rk4Derivative = addStates(addStates(addStates(k1_weighted, k2_weighted), k3_weighted), k4_weighted);

		auto futureState = addStates(state, multStatebyConstant(rk4Derivative, time_step));

		auto normalizedQuaternion = normalizeQuaternion({ futureState[9], futureState[10], futureState[11], futureState[12] });
		futureState[9] = normalizedQuaternion[0];
		futureState[10] = normalizedQuaternion[1];
		futureState[11] = normalizedQuaternion[2];
		futureState[12] = normalizedQuaternion[3];

		return futureState;
	}
}