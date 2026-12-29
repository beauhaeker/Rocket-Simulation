#ifndef CTI_F31_H
#define CTI_F31_H

// The RocketMotor class handles
// -Changing mass with burn time
// -Changing inertia with burn time
// 
// Important info:
// -All private variables use m-k-s units
// -x axis is longitudinal axis, y axis is lateral axis
// --This means radialInertia() and longitudinalInertia return I_xx and I_yy resepctively

#include <vector>
#include <string>

class CTI_F31 {
public:
	CTI_F31();
	double thrust;
	double diameter;
	double length;
	double mass_grams();
	double mass_kg();
	double radialInertia();
	double longitudinalInertia();
	std::vector<std::vector<double>> ThrustCurve;
	
	void initialize(std::string thrustCurveCSV);
	void burn(double timeStep);
private:
	void calculateInertias();
	void loadThrustCurve(std::string fileName);

	double burnTime;

	double Isp;

	double mass;
	double I_xx;
	double I_yy;
};

#endif // CTI_F31_H