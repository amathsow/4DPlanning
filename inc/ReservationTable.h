// This is used by SIPP
#pragma once
#include "ConstraintTable.h"

typedef tuple<int, int, bool> Interval; // [t_min, t_max), has collision

class ReservationTable
{
public:
    const ConstraintTable& constraint_table;
    double agent_speed; // Agent speed for travel time calculations
    double agent_radius; // Agent radius for collision checking
    int start_time;

    ReservationTable(const ConstraintTable& constraint_table, int goal_location, int start_time = 0,
                    double agent_speed = 1.0, double agent_radius = 0.5) :
        constraint_table(constraint_table), goal_location(goal_location),
        start_time(start_time), agent_speed(agent_speed), agent_radius(agent_radius),  
        sit(constraint_table.map_size) {}

    list<tuple<int, int, int, bool, bool> > get_safe_intervals(int from, int to, int lower_bound, int upper_bound);
    Interval get_first_safe_interval(size_t location);
    bool find_safe_interval(Interval& interval, size_t location, int t_min);

private:
    int goal_location;
	// Safe Interval Table (SIT)
	typedef vector< list<Interval> > SIT;
    SIT sit; // location -> [t_min, t_max), num_of_collisions
    void insert2SIT(int location, int t_min, int t_max);
    void insertSoftConstraint2SIT(int location, int t_min, int t_max);
	void updateSIT(int location); // update SIT at the given location
    int get_earliest_arrival_time(int from, int to, int lower_bound, int upper_bound) const;
    int get_earliest_no_collision_arrival_time(int from, int to, const Interval& interval,
                                               int lower_bound, int upper_bound) const;
                                               
    // Helper functions for dynamic conflict detection
    size_t find_agent_at_location(size_t location) const;
    size_t get_agent_location(size_t agent_id, int timestep) const;
};