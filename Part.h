#ifndef PART_H
#define PART_H

class Part {
public: 
	double mass;
	double CGcenterLinePosition; // Distance from nose tip to center of gravity of part
	double I_xx;
	double I_yy;
	double I_zz;

	Part(double partAxialLocation, double partMass, double partI_xx, double part_Iyy, double part_Izz) 
		: CGcenterLinePosition(partAxialLocation), mass(partMass), I_xx(partI_xx), I_yy(part_Iyy), I_zz(part_Izz) {
	}
};


#endif // PART_H