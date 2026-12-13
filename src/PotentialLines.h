#pragma once
#include "Controller.h"
#include "DataRecorder.h"
#include <set>
#include <cmath>
#include <fstream>


extern DataRecorder recorder;

class PotentialLines : public LFTStrategy {

public:

	PotentialLines(iniMap config);
	std::tuple<double, double> calculateAcceleration(Car* ego) override;
	double getAssignedPL(Car* car) { return assigned_pl[car]; }

protected:
	double FrontDistnce;
	double FrontDistanceGipps;
	double BackDistance;
	int leader_count;
	double ForceIndex, DesireVelocityFI;
	double PLBoundaryMargin;
	double PLBoundaryMarginOffsetX;
	double Li, Wi, wx1, wx2, wy, verordnungsindex;
	double Kp2;
	double MINDesiredSpeed, MAXDesiredSpeed;
	double nudge_index, repulse_index;
	int p1, p2;
	double ReactionTime;
	double Deccelerate;
	double MaxBrakeDeceleration;
	double Accelerate;
	double MinSafeGap;
	double BoundaryControlLookAhead, k1_boundary, k2_boundary;
	double off_ramp_sigmoid_mid_point, off_ramp_sigmoid_spread, off_ramp_sigmoid_lambda, off_ramp_additional_kpl;
	std::string PLForceModel;
	std::vector<std::string> speed_mu;
	std::vector<std::string> speed_sigma;
	std::map<int, double> cdf_map;
	std::map<std::string, std::map<std::string, std::string>> modelParams;

	void update() override;

	void finalize_simulation() override;

	void vehicle_exit(Car* car) override;

	std::map <Car*, std::vector<Car*>> leader_map;

	std::map <Car*, double> assigned_pl;

	std::map <Car*, double> original_desired_speeds;

	std::tuple<double, double> calculateNeighbourForces(Car* ego, std::vector<Car*> neighbours);

	std::tuple<double, double> calculatePotentialFunMajorMinorAxis(Car* ego, Car* neighbour);

	std::tuple<double, double> calculateForces(Car* ego, Car* neighbour, double a, double b);

	std::tuple<double, double> calculateTargetSpeedForce(Car* car);

	double calculateSafeVelocity(Car* ego, Car* leader);

	double calculateSafeAcc(Car* ego, std::vector<Car*> leaders);

	std::vector<Car*> calculateLeader(Car* ego, std::vector<Car*> front_neighbors, double count=1);

	// Calculates new lateral accelerations such that the ego vehicle does not cross road boundary 
	double controlRoadBoundary(Car* ego, double ay);

	virtual double calculatePLForce(Car* ego);

	double calculateTargetLineCDF(double vd, double lower_bound, double upper_bound);

	double calculateTargetLineUniform(double vd, double lower_bound, double upper_bound);

	/* The Porbability Integral Transform (PIT) of the pdf used for generating the potential lines.
	* A good link to understand PIT: https://matthewfeickert.github.io/Statistics-Notes/notebooks/Introductory/probability-integral-transform.html
	* It uses the midpoint rule for integration.
	*/
	std::map<int, double> calculate_cdf_vector(double min_speed, double max_speed);

	// Calculates the pdf of the normal distribution at point x
	double normal_pdf(double x, double mu, double sigma);

};