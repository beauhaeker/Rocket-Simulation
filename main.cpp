#include <iostream>
#include "Rocket.h"
#include "RollController.h"
#include "Logger.h"
#include "NavEmulator.h"

using namespace std;

// IMPORTANT INFO ********************************************************************************
// All numbers should be passed in SI base units (kg, meters, seconds), remember to convert FROM g, cm, mm, ms, etc TO those base units
// Angles and angular rates are given in radians
// All vectors are given in x, y, z order {x, y, z}
// Inertial (world) coordinate system is North-West-Up, so +x is north, +y is west, and +z is up
// Body coordinate system has +x axis pointing along rocket from base to tip

// For nav emulator testing
vector<array<double, 4>> kalmanHeadings;

vector<array<double, 5>> finCommands;
vector<array<double, 4>> servoxyzvalues;
vector<array<double, 4>> comRates;

double minDistanceToTarget = 1000.0;
bool targetReached = false;

vector<array<double, 7>> dataforvis;	

// Setup simulation runtime and timestep
double simulationTime = 0.0;
double runTime = 7.0;
double timeStep = 0.001;

double lastLogTime = 0.0;

// Create rocket, controller, and logger objects
Rocket myRocket;
RollController rollController;
Logger dataLogger;
NavEmulator navigator;

// Body definition currently includes AV Bay, thrust mount, etc
double bodyCG = 0.4445; // Measured on Plan-B
double bodyMass = 0.907; // Measured on Plan-B
double body_Ixx = 0.001014; // Measured on Plan-B
double body_Iyy = 0.0658; // Measured on Plan-B
double body_Izz = 0.0658; // Measured on Plan-B

// Params for controller and data logger
int controllerUpdateRate = 200;
double dataLogInterval = 0.001;

// Example pitch and yaw maneuvers so you can see how the fin command array works if you like. 
// To use them just substitute the array of your choice in for rollController.controlAngles() in rocket.update() 
// These directions are only valid if you set an initial heading with a +x component and no y component (-x component reverses them, y component will completely invalidate)
array<double, 4> pitchNorth = { -0.09, 0.0, 0.09, 0.0 };
array<double, 4> pitchSouth = { 0.09, 0.0, -0.09, 0.0 };
array<double, 4> yawEast = { 0.0, 0.09, 0.0, -0.09 };
array<double, 4> yawWest = { 0.0, -0.09, 0.0, 0.09 };

int main() {
	// Physics parameters *******************************************************************************
	// Use to disable drag, gravity, and motor for constant velocity sims, or just for fun
	myRocket.enableDrag =  true;
	myRocket.enableGravity = true;
	myRocket.enableMotor = true;
	myRocket.disableRail();

	// Rocket Initialization *****************************************************************************
	myRocket.railLength = 1.0; // Length of frictionless launch rail
	// Need to add the body as a part object. This can be used later on to separately add the body tube, AV bay, fin can, etc
	myRocket.addPart(bodyCG, bodyMass, body_Ixx, body_Iyy, body_Izz);

	// Set initial conditions
	myRocket.initialHeading = { 0.0, 0.0, 10.0 }; // Set rocket's initial heading vector. Strait vertical isn't recommended, that's a gimbal lock position. Sim can handle it but euler angles may be wonky
	myRocket.windInertialFrame = { 1.0, 0.5, 0.0 }; // The last time we launched was around 6.5 m/s (According to weather app) for reference
	myRocket.omegaBodyFrame = { -1.52, 0.35, 0.11}; // You can simulate rail whip with this. Don't go too crazy with the values remember they're in rad/s
	myRocket.positionInertialFrame = { 4.73, 18.53, 99.97 };
	//myRocket.velocityInertialFrame = {0.0, 0.0, 20.0 }; 
	myRocket.velocityInertialFrame = { 5.58, 11.73, 63.7};

	// Finally initialize the rocket 
	myRocket.initialize();
	myRocket.quaternion = tools::normalizeQuaternion({ 0.19, -0.71, -0.06, -0.68});

	// Initalize nav now that rocket is all set
	navigator.initalize(myRocket);

	// Controller Initialization *************************************************************************
	rollController.initialize3D(controllerUpdateRate);
	//MARTY CODE 
	rollController.setRate = { 0.0, 0.0, 0.0 };


	// Logger Initialization *****************************************************************************
	dataLogger.initialize(dataLogInterval);

	// Burn motor to catch up with initial conditions
	double preBurn = 0.0;
	while (preBurn < 2.5) {
		myRocket.motor.burn(0.001);
		preBurn += 0.001;
	}
	// SIMULATION LOOP
	while (simulationTime < runTime) { // Don't simulate longer than prescribed runtime (See above)

		if (simulationTime < 0.005) {
			myRocket.omegaBodyFrame = { -1.52, 0.35, 0.11 };
			std::cout << "bruh\n";
		}

		rollController.updateController3D(myRocket, simulationTime); // Update error values for PID

		rollController.attitudeController(myRocket); //Determine attitude

		myRocket.update(timeStep, rollController.controlAngles()); // Timestep used for physics model. rollController.controlAngles() returns a 4D vector with each fin's commands

		dataLogger.loggerUpdate(simulationTime, myRocket, rollController, navigator); // Logs rocket and controller data 

		navigator.update(simulationTime, myRocket);

		// Target Waypoint 
		//rollController.targetWaypoint(myRocket, {20.0, 20.0, 200.0}); // Set controller setpoint to target point

		//if (simulationTime > 1.5) {
		//	rollController.enabled = true; 
		//}

		// Manually program some maneuvers 
		// Setrate {yaw,pitch, roll}
		//if (simulationTime > 1.0 && simulationTime <= 2.0) {
		//	rollController.enabled = true;
		//	rollController.setRate = { 1.57, -1.0, 0.2 }; //0, 0, 0.2
		//}
		//else if (simulationTime > 2.0 && simulationTime <= 4.0) {
		//	rollController.setRate = { -1.57, -1.0, 0.2 }; //0, 0, -0.2
		//}
		//else if (simulationTime > 4.0) {
		//	rollController.setRate = { -1.57, -1.56, 0.2 }; //0, 0, 0.2
		//}
		if (simulationTime > 1.5) {
			if (!rollController.enabled) {
				std::cout << "Controller enabled at t = " << simulationTime << " seconds" << std::endl;
				auto tempQuat = tools::quaternionFromZYXEulers( 0.0, -1.0, 0.2 );
				std::cout << "Controller setpoint quaternion: [" << tempQuat[0] << ", " << tempQuat[1] << ", " << tempQuat[2] << ", " << tempQuat[3] << "]" << std::endl;
			}

			rollController.enabled = true;
			rollController.setRate = { 0.0, -1.0, 0.2 }; //0, 0, 0.2	
		}

		finCommands.push_back({ simulationTime, rollController.controlAngles()[0], rollController.controlAngles()[1], rollController.controlAngles()[2], rollController.controlAngles()[3] });

		servoxyzvalues.push_back({ simulationTime, rollController.servoxyz[0], rollController.servoxyz[1], rollController.servoxyz[2] });

		comRates.push_back({ simulationTime, rollController.comRate[0], rollController.comRate[1], rollController.comRate[2] });

		double dt_log = simulationTime - lastLogTime;

		// Log data for visualization every 5 ms to keep file size manageable 
		if (dt_log >= 0.005) {
			dataforvis.push_back({ simulationTime, myRocket.pitch * 57.296, myRocket.yaw * 57.296, myRocket.roll * 57.296, myRocket.positionInertialFrame[0], myRocket.positionInertialFrame[1], myRocket.positionInertialFrame[2] });
			lastLogTime = simulationTime;
		}

		if (rollController.distanceToTarget < minDistanceToTarget) {
			minDistanceToTarget = rollController.distanceToTarget;
		}
		if (rollController.distanceToTarget > minDistanceToTarget && !targetReached) {
			targetReached = true;

			std::cout << "Miss Distance: " << minDistanceToTarget << " meters" << std::endl;
		}
		if (rollController.distanceToTarget < 0.5) {
			std::cout << "Target reached!" << std::endl;
		}

		// Advance simulation time by the timestep
		simulationTime += timeStep;
	}
	// Dump all the data to CSVs
	tools::write5DToCSV("finCommands.csv", finCommands);
	tools::write4DToCSV("servoxyzvalues.csv", servoxyzvalues);
	tools::write4DToCSV("comRates.csv", comRates);
	tools::write7DToCSV("dataforvis.csv", dataforvis);

	dataLogger.dataDump();
}