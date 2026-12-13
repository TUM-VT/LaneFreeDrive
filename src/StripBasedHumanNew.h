/** 
* @brief Stip-based Human Driver Model.
* 
* This file models a human driver in lane-less traffic. It is based on the following paper:
* https://ascelibrary.org/doi/10.1061/%28ASCE%29CP.1943-5487.0000378
*
* @author Arslan Ali Syed <arslan.syed@tum.de>
* @date 17-01-2024
*/

#pragma once
#include "Controller.h"
#include "DataRecorder.h"
#include <vector>
#include <random>
#include <fstream>
#include <unordered_map>

extern DataRecorder recorder;

class NetworkStrips {
public:
	NetworkStrips() {};
	NetworkStrips(double strip_width, double look_ahead_distance);
	void update(Car* car);
	void vehicle_exit(Car* car);
	double getYFromInx(Car* car, int index);
	int getInxFromY(Car* car, double y);
	void shiftAssignedStrip(Car* car, int delta_strip);
	int calculateStripLimit(Car* car);

	double getStripsCount(Car* car) { return boundary_strip_counts[car]; }
	double getBoundaryWidth(Car* car) { return boundary_widths[car]; }
	int getAssignedStripInx(Car* car) { return carAssignedStrip[car]; }

private:
	double strip_width, look_ahead_distance;
	std::map<Car*, int> carAssignedStrip;
	std::map<Car*, double> boundary_widths;
	std::map<Car*, int> boundary_strip_counts;
	std::map<Car*, double> zero_strip_y;
};

class StripBasedHumanNew : public LFTStrategy {

public:
	StripBasedHumanNew(iniMap config);
	std::tuple<double, double> calculateAcceleration(Car* ego) override;
	void update() override;
	void vehicle_exit(Car* car) override;
	void finalize_simulation() override;

private:
	double ReactionTime;
	double Deccelerate;
	double MaxBrakeDeceleration;
	double Accelerate;
	double MinSafeGap;
	double StripWidth;
	double FrontDistance;
	int num_leader;
	double LaneChangeThreshold;
	double Lambda;
	double numStripsConsidered;
	double k1, k2;
	double off_ramp_desire_mid_point, off_ramp_desire_spread, on_ramp_desire_distance;
	double lateral_overlap_buffer;
	std::ofstream StripsChangeFile;
	std::map<Car*, std::vector<double>> driverMemory;
	std::map<Car*, double> ReactionTimesMap;
	std::pair<double, double> ReactionTimeBounds;
	std::mt19937 rng, midpoint_rng, on_ramp_desire_dist_rng;
	std::normal_distribution<double> reaction_distribution;
	std::uniform_real_distribution<double> off_ramp_midpoint_distribution, on_ramp_desire_distance_distribution;
	std::map<Car*, double> off_ramp_midpoint_map, on_ramp_desire_dist_map, on_ramp_covered_lat_dist;
	std::map<Car*, Car*> strategic_map, strategic_map_reverse;
	std::vector<Car*> strategic_removal_list, veh_vaporize_list;
	std::map<std::string, int> follower_count, leader_count;
	NetworkStrips network_strips;

	std::vector<std::pair<double, Car*>> calculateSafeVelocities(Car* ego, std::vector<Car*> front_cars);

	std::vector<Car*> calculateLeader(Car* ego, std::vector<Car*> neighbors, double next_y= std::nan(""), int count=1);

	void updateStripChangeBenefit(Car* ego, std::vector<std::pair<double, Car*>> safeVelMap, double vsafe_current);

	// Add benefits for on-ramp and off-ramp vehicles to the left and right benefits. Return modified left and right benefits.
	std::pair<double, double> addRampBenefits(Car* ego, double left_benefit, double right_benefit);

	bool isSufficientGap(Car* ego, double x, double y, std::vector<Car*> neighbours, bool are_front_neighbours);

	std::pair<bool, bool> isLeftRightChangeWithinStripsRange(Car* ego);

	// Calculate the safe velocity for the ego vehicle with the leader at a certain gap
	double calculateSafeVelocity(Car* ego, Car* leader, double gap);

};