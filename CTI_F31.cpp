#include "CTI_F31.h"
#include "Tools.h"
#include <cmath>

CTI_F31::CTI_F31() : 
	thrust(0),
	diameter(29.0e-3),
	length(98.0e-3),
	burnTime(0),
	Isp(220.0),
	mass(0.102),
	I_xx(1.0723e-5),
	I_yy(8.6995e-5)
{}

void CTI_F31::calculateInertias() {
	double radius = diameter / 2;
	I_xx = 0.5 * mass * radius * radius;
	I_yy = 0.25 * mass * radius * radius;
	I_yy += (1.0 / 12.0) * mass * length * length;
}

void CTI_F31::loadThrustCurve(std::string fileName) {
	ThrustCurve = tools::extractCSVData(fileName);	
}

double CTI_F31::mass_grams() {
	return mass * 1000;
}

double CTI_F31::mass_kg() {
	return mass;
}

double CTI_F31::radialInertia() {
	return I_xx;
}

double CTI_F31::longitudinalInertia() {
	return I_yy;
}

void CTI_F31::initialize(std::string thrustCurveCSV) {
	thrust = 0;
	diameter = 29.0e-3;	
	length = 124.0e-3;
	Isp = 194.0;
	mass = 0.151;
	I_xx = 1.6e-5;
	I_yy = 2.01e-4;
	calculateInertias();
	loadThrustCurve(thrustCurveCSV);
}

void CTI_F31::burn(double timeStep) {
	thrust = tools::interpolateCurve(ThrustCurve, burnTime);
	//thrust = 0.0;
	double massFlowRate = thrust / (Isp * 9.81);
	mass -= massFlowRate * timeStep;
	calculateInertias();
	burnTime += timeStep;
}

