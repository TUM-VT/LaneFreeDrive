#include "StripBasedHumanNew.h"
#include "Controller.h"
#ifdef __unix__
#include "LaneFree_linux.h"
#elif defined(WIN32)
#include <LaneFree.h>
#endif
#include <vector>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <numeric>
#include <set>
#include <random>
#include <iostream>
#include <iomanip>

using std::map;
using std::string;
using std::vector;
using std::tuple;


NetworkStrips::NetworkStrips(double strip_width, double look_ahead_distance) {
	this->strip_width = strip_width;
	this->look_ahead_distance = look_ahead_distance;
}

void NetworkStrips::update(Car* car) {
	double last_assigned_y = std::nan("");
	if (carAssignedStrip.find(car) != carAssignedStrip.end()) {
		last_assigned_y = getYFromInx(car, carAssignedStrip[car]);
	}

	// For simplicity, strips are calculated according to the road boundaries which can be different from the actual road boundaries.
	// This assumes that the first strip starts at the lateral location of the the right most boundary.
	auto [left_boundary_dist, right_boundary_dist] = car->calDistanceToBoundary(look_ahead_distance, 0);
	boundary_widths[car] = left_boundary_dist + right_boundary_dist;
	boundary_strip_counts[car] = floor((left_boundary_dist + right_boundary_dist) / strip_width);
	// also track the lateral location of the zero strip relative to the right side of the current edge.
	zero_strip_y[car] = car->getY() - right_boundary_dist;

	if (carAssignedStrip.find(car) == carAssignedStrip.end()) {
		double car_start_y = right_boundary_dist - car->getWidth() / 2.0;
		carAssignedStrip[car] = std::max(0.0, floor(car_start_y / strip_width));
	}

	// If its a merging vehicle on the on-ramp and not on the acceleration lane, then assign the strip that is closest to the last assigned strip. 
	// This is related to the changing boundaries and the additional movement that may happen due to this.
	if (car->getIfOnRampVeh() && car->calRampDistance() > -1 && !car->isOnAccLane()) {
		carAssignedStrip[car] = getInxFromY(car, last_assigned_y);
	}

	// Due to changing boundary values it is possible that the vehicle position is now out of the boundary strip limits. 
	// In this case, we assign the vehicle to the closest strip within the limits.
	if (left_boundary_dist < 0) {
		carAssignedStrip[car] = calculateStripLimit(car);
	}
	else if (right_boundary_dist < 0) {
		carAssignedStrip[car] = 0;
	}
}

void NetworkStrips::vehicle_exit(Car* car) {
	carAssignedStrip.erase(car);
	boundary_widths.erase(car);
	boundary_strip_counts.erase(car);
	zero_strip_y.erase(car);
}

double NetworkStrips::getYFromInx(Car* car, int index) {
	if (index > boundary_strip_counts[car]) {
		throw std::invalid_argument("received out of index value for the boundaries of car");
	}
	return strip_width * index + zero_strip_y[car];
}

int NetworkStrips::getInxFromY(Car* car, double y) {
	double y_relative_to_zero_strip = y - zero_strip_y[car];
	int strip_inx = floor(y_relative_to_zero_strip / strip_width);
	if (strip_inx < 0 || strip_inx > boundary_strip_counts[car]) {
		strip_inx = std::max(0, strip_inx);
		strip_inx = std::min(strip_inx, boundary_strip_counts[car]);
	}
	return strip_inx;
}

void NetworkStrips::shiftAssignedStrip(Car* car, int delta_strip) {
	int strip_inx = carAssignedStrip[car];
	int new_strip_inx = strip_inx + delta_strip;
	if (new_strip_inx < 0 || new_strip_inx > boundary_strip_counts[car]) {
		throw std::invalid_argument("received out of index value for strip");
	}
	carAssignedStrip[car] = new_strip_inx;
}

int NetworkStrips::calculateStripLimit(Car* car) {
	double max_y = boundary_widths[car] - car->getWidth();
	int max_strip = floor(max_y / strip_width);
	return max_strip;
}

void StripBasedHumanNew::update() {
	for (auto& [car_id, car] : carsMap) {
		if (car->getLFTStrategy() == this) {
			network_strips.update(car);
		}
		if (std::isnan(ReactionTime)) {
			if (ReactionTimesMap.find(car) == ReactionTimesMap.end()) {
				double rt = -1;
				while (rt < 0) {
					rt = std::clamp(reaction_distribution(rng), ReactionTimeBounds.first, ReactionTimeBounds.second);
					if (rt < 0) {
						std::cout << "\nNegative Reaction Time " << rt << " drew from the distribution for Human driver " << car->getVehName() << " .Trying again.";
					}
				}
				ReactionTimesMap[car] = rt;
			}
		}
	}
	for (Car* car : strategic_removal_list){
		strategic_map_reverse.erase(strategic_map[car]);
		strategic_map.erase(car);
	}
	strategic_removal_list.clear();

	for (Car* car : veh_vaporize_list) {
		removeVehicle(car);
	}
	veh_vaporize_list.clear();
	
}

void StripBasedHumanNew::vehicle_exit(Car* car) {
	driverMemory.erase(car);
	ReactionTimesMap.erase(car);
	network_strips.vehicle_exit(car);
	if (strategic_map.find(car) != strategic_map.end()) {
		strategic_map_reverse.erase(strategic_map[car]);
		strategic_map.erase(car);
	}
}

StripBasedHumanNew::StripBasedHumanNew(iniMap config) : LFTStrategy(config) {
	printf("Setting parameters for Strip Based Human Driver strategy\n");
	map<string, string> secParam = config["Strip Based Human Parameters"];

	if (secParam["ReactionTime"].compare("RANDOM") == 0) {
		ReactionTime = std::nan("");
		rng = std::mt19937(getInt(config["General Parameters"], "seed"));
		std::vector<string> reaction_range = splitString(secParam["ReactionTimeRange"], ",");
		reaction_distribution = std::normal_distribution<double>(std::stod(reaction_range[0]), std::stod(reaction_range[1]));
		std::vector<string> bounds = splitString(secParam["ReactionTimeBounds"], ",");
		ReactionTimeBounds = { std::stod(bounds[0]), std::stod(bounds[1]) };
	}
	else {
		ReactionTime = getDouble(secParam, "ReactionTime");
	}
	k1 = getDouble(secParam, "k1");
	k2 = getDouble(secParam, "k2");
	std::vector<string> off_ramp_midpoint_range = splitString(secParam["off_ramp_desire_mid_point"], ",");
	if (off_ramp_midpoint_range.size() > 1) {
		off_ramp_desire_mid_point = std::nan("");
		midpoint_rng = std::mt19937(getInt(config["General Parameters"], "seed"));
		off_ramp_midpoint_distribution = std::uniform_real_distribution<double>(
			std::stod(off_ramp_midpoint_range[0]), std::stod(off_ramp_midpoint_range[1]));
	}
	else {
		off_ramp_desire_mid_point = getDouble(secParam, "off_ramp_desire_mid_point");
	}
	off_ramp_desire_spread = getDouble(secParam, "off_ramp_desire_spread");
	std::vector<string> on_ramp_distaces = splitString(secParam["on_ramp_desire_distance"], ",");
	if (on_ramp_distaces.size() > 1) {
		on_ramp_desire_distance = std::nan("");
		on_ramp_desire_dist_rng = std::mt19937(getInt(config["General Parameters"], "seed"));
		on_ramp_desire_distance_distribution = std::uniform_real_distribution<double>(
			std::stod(on_ramp_distaces[0]), std::stod(on_ramp_distaces[1]));
	}
	else {
		on_ramp_desire_distance = getDouble(secParam, "on_ramp_desire_distance");
	}
	StripWidth = getDouble(secParam, "StripWidth");
	FrontDistance = getDouble(secParam, "FrontDistance");
	num_leader = getInt(secParam, "leader_count");
	Deccelerate = getDouble(secParam, "Deceleration");
	MaxBrakeDeceleration = getDouble(secParam, "MaxBrakeDeceleration");
	Accelerate = getDouble(secParam, "Acceleration");
	MinSafeGap = getDouble(secParam, "MinSafeGap");
	Lambda = getDouble(secParam, "Lambda");
	numStripsConsidered = -std::log(0.01) / Lambda;
	LaneChangeThreshold = getDouble(secParam, "LaneChangeThreshold");
	lateral_overlap_buffer = getDouble(secParam, "lateral_overlap_buffer");
	string file_path = secParam["StripsChangeFile"];
	if (file_path.compare("") != 0) {
		StripsChangeFile.open(file_path);
		StripsChangeFile << "Time,Vehicle,From,To,Willingness Right,Willingness Left\n";
	}
	network_strips = NetworkStrips(StripWidth, getDouble(secParam, "StripsLookAheadDistance"));
}

double StripBasedHumanNew::calculateSafeVelocity(Car* ego, Car* leader, double gap) {
	double reaction_time = std::isnan(ReactionTime) ? ReactionTimesMap[ego]: ReactionTime;
	double a = reaction_time * Deccelerate;
	double radicand = a * a + pow(leader->getSpeedX(), 2) + 2 * Deccelerate * (gap - MinSafeGap);
	double vsafe = std::max(0.0, -a + sqrt(std::max(0.0, radicand)));
	return vsafe;
}

std::vector<Car*> StripBasedHumanNew::calculateLeader(Car* ego, std::vector<Car*> neighbors, double next_y, int count) {
	std::vector<Car*> leaders;;
	double step = get_time_step_length();
	double delta_y = 0;
	if (!std::isnan(next_y)) 
		delta_y = next_y - ego->getY();
	for (Car* car : neighbors) {
		double delta_y_neighbor = car->getSpeedY() * step;
		double lateral_distance = std::abs(ego->getRelativeDistanceY(car) - delta_y + delta_y_neighbor);
		if (lateral_distance <= (ego->getWidth() + car->getWidth()) / 2.0 + lateral_overlap_buffer) {
			leaders.push_back(car);
			if (leaders.size() >= count)
				break;
		}
	}
	return leaders;
}

std::vector<std::pair<double, Car*>> StripBasedHumanNew::calculateSafeVelocities(Car* ego, vector<Car*> front_cars) {

	int edge_strips_count = network_strips.getStripsCount(ego);
	int ego_lw_strip = network_strips.getAssignedStripInx(ego);
	int ego_up_strip = network_strips.getInxFromY(ego, ego->getY() + ego->getWidth() / 2.0) + 1;
	int numocc = ego_up_strip - ego_lw_strip;
	int count_indices = 0;

	std::vector<std::pair<double, Car*>> safe_velocity_map(edge_strips_count,{ std::nan(""), nullptr });

	for (Car* car : front_cars) {
		int car_lw_inx = network_strips.getInxFromY(ego, car->getY() - car->getWidth() / 2.0);
		int car_up_inx = network_strips.getInxFromY(ego, car->getY() + car->getWidth() / 2.0);
		car_up_inx += 1;

		int overlap_lower = std::max(car_lw_inx - numocc, 0);
		int overlap_upper = std::min(car_up_inx, edge_strips_count - 1);

		double gap = ego->getRelativeDistanceX(car) - car->getLength() / 2.0 - ego->getLength() / 2.0;
		double safe_vel = calculateSafeVelocity(ego, car, gap);
		if (gap < 0) {
			safe_vel = 0;
		}

		for (int k = overlap_lower; k <= overlap_upper; k++) {
			if (safe_velocity_map[k].second == nullptr) {
				count_indices++;
				safe_velocity_map[k] = { safe_vel, car };
			}
		}
		if (count_indices >= edge_strips_count) {
			break;
		}
	}
	return safe_velocity_map;
}

std::pair<bool, bool> StripBasedHumanNew::isLeftRightChangeWithinStripsRange(Car* ego) {
	int total_strips = network_strips.getStripsCount(ego);
	int current_strip = network_strips.getAssignedStripInx(ego);
	int upper_current_strip = network_strips.getInxFromY(ego, ego->getY() + ego->getWidth() / 2.0) + 1;
	int numOccupied = upper_current_strip - current_strip;

	bool left{ true }, right{ true };
	// If the driver is on the edges of the road, then set the corresponding side infeasible
	if (current_strip <= 1) {
		right = false;
	}
	else if (current_strip + numOccupied >= total_strips) {
		left = false;
	}
	return { left, right };
}

void StripBasedHumanNew::updateStripChangeBenefit(Car* ego, std::vector<std::pair<double, Car*>> safeVelMap, double vsafe_current) {
	int total_strips = network_strips.getStripsCount(ego);
	int current_strip = network_strips.getAssignedStripInx(ego);
	int left_most = std::min(current_strip + (int)numStripsConsidered, total_strips - 1);
	int right_most = std::max(current_strip - (int)numStripsConsidered, 0);

	// Initiate driver memory for new cars
	if (driverMemory.find(ego) == driverMemory.end()) {
		driverMemory[ego] = { 0, 0 };
	}

	double right = 0;
	double left = 0;
	for (int inx = right_most; inx < left_most + 1; inx++) {
		double vsafe_neighbour = ego->getDesiredSpeed();
		auto [vsafe, car] = safeVelMap[inx];
		if (car != nullptr) {
			vsafe_neighbour = vsafe;
		}

		double diff_inx = std::abs(current_strip - inx);
		double benefit = ((vsafe_neighbour - vsafe_current) / ego->getDesiredSpeed()) * std::exp(-Lambda * diff_inx);
		if (inx < current_strip) {
			right += benefit;
		}
		else if (inx > current_strip) {
			left += benefit;
		}
	}

	if (left > 0) {
		driverMemory[ego][0] += left;
	}
	else {
		driverMemory[ego][0] /= 2.0;
	}

	if (right > 0) {
		driverMemory[ego][1] += right;
	}
	else {
		driverMemory[ego][1] /= 2.0;
	}

	// If the driver is on the edges of the road, then set the corresponding driver memory to 0
	auto [left_change, right_change] = isLeftRightChangeWithinStripsRange(ego);
	if (!right_change) {
		driverMemory[ego][1] = 0;
	}
	else if (!left_change) {
		driverMemory[ego][0] = 0;
	}

}

std::pair<double, double> StripBasedHumanNew::addRampBenefits(Car* ego, double left_benefit, double right_benefit) {

	double new_left {left_benefit}, new_right {right_benefit};
	// If it is an off-ramp vehicle, then add additional benefit to the right side
	if (ego->getIfOffRampVeh()) {
		new_left = 0;
		double dist_to_off_ramp = ego->calRampDistance();
		if (dist_to_off_ramp > -1) {
			double mid_point = off_ramp_desire_mid_point;
			if (std::isnan(off_ramp_desire_mid_point)) {
				if (off_ramp_midpoint_map.find(ego) == off_ramp_midpoint_map.end()) {
					off_ramp_midpoint_map[ego] = off_ramp_midpoint_distribution(midpoint_rng);
				}
				mid_point = off_ramp_midpoint_map[ego];
			}
			double benefit = 1 / (1 + std::exp((dist_to_off_ramp - mid_point) / off_ramp_desire_spread));
			double lateral_ratio = ego->getY() / (network_strips.getBoundaryWidth(ego) - ego->getWidth());
			benefit = LaneChangeThreshold * lateral_ratio * benefit;
			new_right += benefit;
		}
	}

	// If it is an on-ramp vehicle on the acceleration lane, then add additional benefit to the left side
	if (ego->getIfOnRampVeh()) {
		double dist_on_ramp = ego->calRampDistance(false);
		if (dist_on_ramp > -1) {
			if (ego->isOnAccLane()) {
				double desire_dist = on_ramp_desire_distance;
				if (std::isnan(on_ramp_desire_distance)) {
					if (on_ramp_desire_dist_map.find(ego) == on_ramp_desire_dist_map.end()) {
						on_ramp_desire_dist_map[ego] = on_ramp_desire_distance_distribution(on_ramp_desire_dist_rng);
					}
					desire_dist = on_ramp_desire_dist_map[ego];
				}
				if (dist_on_ramp > desire_dist) {
					new_left = LaneChangeThreshold + 1e-6;
				}
			}
			// Don't move to the right side
			new_right = 0;
		}
	}

	auto [left_change, right_change] = isLeftRightChangeWithinStripsRange(ego);
	if (!right_change) {
		new_right = 0;
	}
	else if (!left_change) {
		new_left = 0;
	}
	return { new_left, new_right };
}


bool StripBasedHumanNew::isSufficientGap(Car* ego, double x, double y, vector<Car*> neighbours, bool are_front_neighbours) {

	bool sufficient_gap = true;
	std::vector<Car*> overlap_cars = calculateLeader(ego, neighbours, y, 1);
	if (overlap_cars.size() > 0) {
		Car* overlap_car = overlap_cars[0];
		double diff_vel_x = ego->getSpeedX() - overlap_car->getSpeedX();
		double brake_distance = pow(diff_vel_x, 2) / (2 * Deccelerate) + MinSafeGap;
		double gap;
		if (are_front_neighbours) {
			gap = ego->getRelativeDistanceX(overlap_car);
		}
		else {
			gap = overlap_car->getRelativeDistanceX(ego);
		}
		gap = gap - overlap_car->getLength() / 2.0 - ego->getLength() / 2.0;

		if (gap < brake_distance) {
			sufficient_gap = false;
		}
	}
	return sufficient_gap;

}

tuple<double, double> StripBasedHumanNew::calculateAcceleration(Car* ego) {
	vector<Car*> front_cars = getNeighbours(ego, FrontDistance);
	vector<Car*> back_cars = getNeighbours(ego, -FrontDistance);

	/* Calculate the longitudinal acceleration */
	double sim_time = get_current_time_step() * get_time_step_length();
	std::vector<Car*> strategicleaders;
	// Check for the strategic leader in case of on ramp
	if (strategic_map.find(ego) != strategic_map.end()) {
		Car* other_car = strategic_map[ego];
		// If the other vehicle is already leader, then there is no need for extra measure
		if ((!other_car->isOnAccLane() && !ego->isOnAccLane())
			|| ego->getRelativeDistanceX(other_car) < 0
			) {
			//double time = get_time_step_length() * get_current_time_step();
			//if (other_car->getX() < ego->getX())
			//	std::cout << "\nTime:" << time << "\t Leader behind follower, removing strategic pair \t" << ego->getVehName() << "\t" << other_car->getVehName() << "\n";
			//else
			//	std::cout << "\nTime:" << time << "\t removing strategic pair \t" << ego->getVehName() << "\t" << other_car->getVehName() << "\n";
			strategic_removal_list.push_back(ego);
		}
		else {
			strategicleaders.push_back(other_car);
		}
	}

	std::vector<Car*> normal_leaders = calculateLeader(ego, front_cars, nan(""), num_leader);
	if (recorder.enabled("ttc") && normal_leaders.size() > 0) {
		Car* leader = normal_leaders[0];
		double relative_speed = ego->getSpeedX() - leader->getSpeedX();
		if (relative_speed > 0) {
			double lead_gap = ego->getRelativeDistanceX(leader) - leader->getLength() / 2.0 - ego->getLength() / 2.0;
			double TTC = lead_gap / relative_speed;
			recorder.write("ttc", "{:.2f},{},{},{},{:.2f},{:.2f},{:.2f},{:.2f}",
				sim_time, ego->getCurrentEdgeName(), ego->getVehName(), leader->getVehName(), lead_gap, ego->getSpeedX(), leader->getSpeedX(), TTC);
		}
	}

	std::vector<Car*> leaders;
	for (Car* c : strategicleaders) {
		leaders.push_back(c);
	}
	for (Car* c : normal_leaders) {
		leaders.push_back(c);
	}
			
	double desired_speed = ego->getDesiredSpeed();
	double time_step = get_time_step_length();
	double accelerate = Accelerate * (1 - std::pow(ego->getSpeedX() / ego->getDesiredSpeed(), 4));
	double vsafe_x{ desired_speed }, safe_ax{ 1000 }, vx{ ego->getSpeedX() };
	if (leaders.size() > 0) {
		double reaction_time = std::isnan(ReactionTime) ? ReactionTimesMap[ego] : ReactionTime;
		Car* leader = leaders[0];
		for (Car* lcar : leaders) {
			double gap = ego->getRelativeDistanceX(lcar) - lcar->getLength() / 2.0 - ego->getLength() / 2.0;
			double vs = calculateSafeVelocity(ego, lcar, gap);
			if (vs < vsafe_x) {
				vsafe_x = vs;
			}
		}

		safe_ax = std::max((vsafe_x - vx) / reaction_time, -Deccelerate);
		if (safe_ax < 0) {
			// Check if the allowed deceleration is sufficient to make ego vehicle acquire vsafe behind the leader, otherwise use higher deceleration
			if (MaxBrakeDeceleration > 0) {
				double brake_distance = 0.5 * pow(vsafe_x - vx, 2) / Deccelerate + MinSafeGap;
				double gap = ego->getRelativeDistanceX(leader) - leader->getLength() / 2.0 - ego->getLength() / 2.0;
				if (brake_distance > gap) {
					double req_ax = pow(vx, 2) / (2.0 * (gap - MinSafeGap) + pow(leader->getSpeedX(), 2) / MaxBrakeDeceleration);
					// std::cout << "\n" << ego->getVehName() << "\t" << leader->getVehName() << "\told_acc: " << safe_ax << "\tnew_acc: " << req_ax;
					safe_ax = -std::min(std::abs(req_ax), MaxBrakeDeceleration);
				}
			}
		}
	}
	double ax = std::min(accelerate, safe_ax);

	std::vector<std::pair<double, Car*>> safe_vel_map = calculateSafeVelocities(ego, front_cars);

	/* Calculate lateral acceleration */
	updateStripChangeBenefit(ego, safe_vel_map, vsafe_x);

	auto [left_benefit, right_benefit] = addRampBenefits(ego, driverMemory[ego][0], driverMemory[ego][1]);

	int current_strip = network_strips.getAssignedStripInx(ego);
	double target_y = network_strips.getYFromInx(ego, current_strip) + ego->getWidth() / 2.0;
	double next_x = ego->getX() + ego->getSpeedX() * time_step + 0.5 * ax * pow(time_step, 2);

	if ((left_benefit > LaneChangeThreshold) || (right_benefit > LaneChangeThreshold)) {
		int delta_inx = (left_benefit > right_benefit) ? 1 : -1;
		if (current_strip + delta_inx <= network_strips.calculateStripLimit(ego)) {

			double new_y = network_strips.getYFromInx(ego, current_strip + delta_inx) + ego->getWidth() / 2.0;
			bool is_sufficient_gap_front = isSufficientGap(ego, next_x, new_y, front_cars, true);
			bool is_sufficient_gap_back = isSufficientGap(ego, next_x, new_y, back_cars, false);
			if (is_sufficient_gap_front && is_sufficient_gap_back) {
				target_y = new_y;
				network_strips.shiftAssignedStrip(ego, delta_inx);
				if (StripsChangeFile.is_open()) {
					double time = get_time_step_length() * get_current_time_step();
					StripsChangeFile << time << "," << ego->getVehName() << "," << current_strip << "," << current_strip + delta_inx << "," << right_benefit << "," << left_benefit << "\n";
				}
			}
		}
	}
	double ay = -k1 * (ego->getY() - target_y) - k2 * ego->getSpeedY();
	double next_y = ego->getY() + ego->getSpeedY() * time_step + 0.5 * ay * pow(time_step, 2);
	bool is_sufficient_gap_front = isSufficientGap(ego, next_x, next_y, front_cars, true);
	bool is_sufficient_gap_back = isSufficientGap(ego, next_x, next_y, back_cars, false);
	if (!(is_sufficient_gap_front && is_sufficient_gap_back)) {
		ay = - ego->getSpeedY() / time_step;
		// If the ego is an on-ramp vehicle on the acceleration lane, then mark other vehicles for making space
		if (ego->getIfOnRampVeh() && ego->isOnAccLane()){

			// If the vehicle is at the end of the acceleration lane and could not merge, then simply remove the vehicle from the simulation
			if (ego->calRampDistance(true) < 20) {
				std::cout << "\nMarking vehicle " << ego->getVehName() << " for removal as it could not merge.\t" << ego->calRampDistance(true) << "\t" << ego->getSpeedX() << "\t" << ego->getAccX() << "\n";
				veh_vaporize_list.push_back(ego);
			}
			else {
				Car* strategic_follower, * strategic_leader;
				if (!is_sufficient_gap_front) {
					strategic_leader = calculateLeader(ego, front_cars, next_y, 1)[0];
					strategic_follower = ego;
				}
				else if (!is_sufficient_gap_back) {
					strategic_follower = calculateLeader(ego, back_cars, next_y, 1)[0];
					strategic_leader = ego;
				}

				if (strategic_follower->getLFTStrategy() == this &&
					!((strategic_map.find(strategic_follower) != strategic_map.end() && strategic_map[strategic_follower] == strategic_leader)
						|| (strategic_map_reverse.find(strategic_follower) != strategic_map_reverse.end() && strategic_map_reverse[strategic_follower] == strategic_leader))
					) {
					double time = get_time_step_length() * get_current_time_step();
					//std::cout << "\nTime: " << time << "\t marking strategic follwer, leader:\t" << strategic_follower->getVehName() << "\t" << strategic_leader->getVehName() << "\n";

					if (follower_count.find(strategic_follower->getVehName()) == follower_count.end()) {
						follower_count[strategic_follower->getVehName()] = 1;
					}
					else {
						follower_count[strategic_follower->getVehName()]++;
						//std::cout << "\nWarning: " << "\t Follower count \t" << strategic_follower->getVehName() << "\t" << follower_count[strategic_follower->getVehName()] << "\n";
					}

					if (leader_count.find(strategic_leader->getVehName()) == leader_count.end()) {
						leader_count[strategic_leader->getVehName()] = 1;
					}
					else {
						leader_count[strategic_leader->getVehName()]++;
						//std::cout << "\nWarning: " << "\t Leader count \t" << strategic_leader->getVehName() << "\t" << leader_count[strategic_leader->getVehName()] << "\n";
					}
					strategic_map[strategic_follower] = strategic_leader;
					strategic_map_reverse[strategic_leader] = strategic_follower;
				}
			}

		}
	}


	return std::make_tuple(ax, ay);
}

void StripBasedHumanNew::finalize_simulation() {
	if (StripsChangeFile.is_open()) {
		StripsChangeFile.close();
	}
}