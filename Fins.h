#ifndef FINS_H
#define FINS_H	

#include "Tools.h"

using std::array;

// Everything in m-k-s units, x axis is longitudinal axis, y axis is lateral axis

class Fins {
public:
	Fins();
	// Used calculate dynamic pressure
	double airDensity;
	// Lift derivative of 2D airfoil, dCl/dalpha
	double liftDerivative_InfiniteSpan;
	// Fin planform geometry
	double centerLinePosition; // Distance from the nose tip to leading edge of root chord
	double rootChordLength;
	double tipChordLength;
	double span; 
	double sweepLength; // Distance from leading edge of root chord to leading edge of tip chord
	double bodyRadius; // Used to calculate body interference effects on fin lift
	double CGcenterLinePosition; // Distance from the nose tip to the center of gravity of the rocket, used to calculate moment arm of fin lift force about CG

	// Number of integration points for fin lift and moment calculation
	int finIntegrationPoints;

	// Angle between fin plane and vertical plane (radians)
	double fin1CantAngle; 
	double fin2CantAngle;
	double fin3CantAngle;
	double fin4CantAngle;

	void initialize(double airDensity, double centerLinePosition, double CGcenterLinePosition, double rootChordLength, double tipChordLength, double span, double sweepLength, double bodyRadius);
	array<double, 3> totalFinForce(array<double, 3> velocityBodyFrame, array<double, 3> omega);
	array<double, 3> totalFinMoment(array<double, 3> vvelocityBodyFrame, array<double, 3> omega);
private:
	// Refer to "Reference Frames - R2" for defintions of fin coordinate systems
	array<double, 3> finX;
	array<double, 3> fin1Y;
	array<double, 3> fin1Z;
	array<double, 3> fin2Y;
	array<double, 3> fin2Z;
	array<double, 3> fin3Y;
	array<double, 3> fin3Z;
	array<double, 3> fin4Y;
	array<double, 3> fin4Z;

	// Calculated on initialization. Constant for a give fin geometry
	double singleFInArea;
	double aspectRatio;
	double sweepAngle; 
	double planformCorrelationParameter; 
	double bodyInterferenceFactor; // Used to calculate body interference effects on fin lift
	double liftDerivative_FiniteSpan; // Lift derivative at finite aspect ratio
	array<double, 3> localCenterOfPressure; // Center of pressure location relative to leading edge of root chord
	array<double, 3> fin1CenterOfPressure;
	array<double, 3> fin2CenterOfPressure;
	array<double, 3> fin3CenterOfPressure;
	array<double, 3> fin4CenterOfPressure;


	double dynamicPressure(array<double, 3> airVelocityBodyFrame);
	array<double, 6> singleFinForceMoment(array<double, 3> velocityBodyFrame, double finCantAngle, array<double, 3> omega, array<double, 3> finY, array<double, 3> finZ);

	array<double, 3> fin1LiftVector;
	array<double, 3> fin2LiftVector;
	array<double, 3> fin3LiftVector;
	array<double, 3> fin4LiftVector;

	array<double, 3> fin1MomentVector;
	array<double, 3> fin2MomentVector;
	array<double, 3> fin3MomentVector;
	array<double, 3> fin4MomentVector;
};

#endif // FIN_H