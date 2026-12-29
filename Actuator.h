#ifndef ACTUATOR_H
#define ACTUATOR_H

class Actuator {
public:
	Actuator();
	double maxLimit; 
	double minLimit;
	double rate;
	double commandedPosition;
	void setPosition(double position);
	void actuate(double command, double timeStep);
	double getPosition();
private:
	double currentPosition;
};



#endif // ACTUATOR_H