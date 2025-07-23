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
    double start_time;

    ReservationTable(size_t agent_id, const ConstraintTable& constraint_table, 
                    int goal_location, double start_time = 0,
                    double agent_speed = 1.0, double agent_radius = 0.5);

    ReservationTable(const ConstraintTable& constraint_table, int goal_location, 
                    double start_time = 0,
                    double agent_speed = 1.0, double agent_radius = 0.5);

    // Simplified: Get intervals where vertex 'location' is free from hard constraints (CT, landmarks)
    // starting at or after 'earliest_time'.
    list<Interval> get_vertex_safe_intervals(int location, double earliest_time, double upper_bound);

    // Simplified: Find the first interval where vertex 'location' is free from hard constraints
    // starting at or after 'start_after_time'. Returns true if found.
    bool find_first_vertex_safe_interval(Interval& interval, int location, double start_after_time);

private:
    int goal_location;
    size_t current_agent_id = SIZE_MAX; // Agent ID for geometric collision checking
    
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

    // Modified: Update SIT only based on hard constraints (CT, landmarks)
	void updateSIT_vertex_only(int location);

    std::pair<size_t, size_t> get_agent_move(size_t agent_id, int timestep) const;
    
    // NEW: Geometric collision detection methods
    void insertGeometricCollisionConstraints(int location);
    void insertGeometricCollisionConstraintsForMovement(int from_location, int to_location, 
                                                       double move_start_time, double move_end_time);
    
    // Helper method for distance calculation
    double calculateDistance3D(int loc1, int loc2) const;
};