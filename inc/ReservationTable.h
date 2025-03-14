// This is used by SIPP
#pragma once
#include "ConstraintTable.h"

// Modified to handle continuous time intervals
typedef tuple<double, double, bool> TimeInterval; // [t_min, t_max), has_collision

class ReservationTable
{
public:
    const ConstraintTable& constraint_table;

    ReservationTable(const ConstraintTable& constraint_table, int goal_location) :
        constraint_table(constraint_table), goal_location(goal_location), sit(constraint_table.map_size) {}

    // Modified to handle continuous time
    list<tuple<double, double, double, bool, bool>> get_safe_intervals(
        int from, int to, double lower_bound, double upper_bound);
    TimeInterval get_first_safe_interval(size_t location);
    bool find_safe_interval(TimeInterval& interval, size_t location, double t_min);

private:
    int goal_location;
    // Safe Interval Table (SIT) - modified for continuous time
    typedef vector<list<TimeInterval>> SIT;
    SIT sit; // location -> list of safe intervals

    void insert2SIT(int location, double t_min, double t_max);
    void insertSoftConstraint2SIT(int location, double t_min, double t_max);
    void updateSIT(int location);
    
    // New methods for continuous time collision checking
    bool checkCollisionInInterval(int from, int to, double start_time, double end_time) const;
    double getEarliestSafeArrival(int from, int to, double start_time, const TimeInterval& interval) const;
    
    // Helper method to check specific conflict types
    bool checkPursuitConflict(const Point3D& pos1, const Point3D& pos2, 
                            const Vector3D& vel1, const Vector3D& vel2) const;
    bool checkHeadOnConflict(const Point3D& pos1, const Point3D& pos2,
                            const Vector3D& vel1, const Vector3D& vel2) const;

    bool checkIntersectionConflict(const Point3D& pos1, const Point3D& pos2, const Vector3D& vel1, const Vector3D& vel2, size_t agent1, size_t agent2) const;
    
 
};