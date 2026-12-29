#ifndef BODY_H
#define BODY_H

#include "Tools.h"

using std::array;

// Everything in m-k-s units, x axis is longitudinal axis, y axis is lateral axis

// This only works for bodies with a fineness ratio of 10.94 at the moment

class Body {
public:
	Body();
	double airDensity;
	double CGcenterLinePosition; // Distance from the nose tip to the center of gravity of the rocket, used to calculate moment arm of fin lift force about CG
	double radius;
	double dragCoefficient;
	double bodyAOA; 
	double a_1_liftCalcTerm;
	double a_2_liftCalcTerm;
	double b_1_momentCalcTerm; // Used to calculate moment coefficient of body drag force about CG
	double crossSectionalArea;
	void initialize(double airDensity, double CGcenterLinePosition, double radius);
	array<double, 3> forceVector(array<double, 3> airVelocityBodyFrame);
	array<double, 3> momentVector(array<double, 3> airVelocityBodyFrame);
private:
	void calculateBodyAOA(array<double, 3> airVelocityBodyFrame);
	double CPcenterLinePosition(array<double, 3> airVelocityBodyFrame); // Distance from the nose tip to the center of pressure of the body, used to calculate moment arm of body drag force about CG
	double dynamicPressure(array<double, 3> airVelocityBodyFrame);
};

#endif // BODY_H