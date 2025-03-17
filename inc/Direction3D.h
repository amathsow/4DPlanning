#pragma once
#include "Instance.h"

// Enum to represent all possible directions in 3D space, including diagonals
enum Direction3D {
    NORTH,       // Movement along the positive Y-axis
    SOUTH,       // Movement along the negative Y-axis
    EAST,        // Movement along the positive X-axis
    WEST,        // Movement along the negative X-axis
    UP,          // Movement along the positive Z-axis
    DOWN,        // Movement along the negative Z-axis
    NORTH_EAST,  // Diagonal movement in the XY plane (positive X and Y)
    NORTH_WEST,  // Diagonal movement in the XY plane (negative X, positive Y)
    SOUTH_EAST,  // Diagonal movement in the XY plane (positive X, negative Y)
    SOUTH_WEST,  // Diagonal movement in the XY plane (negative X and Y)
    NORTH_UP,    // Diagonal movement in the YZ plane (positive Y and Z)
    NORTH_DOWN,  // Diagonal movement in the YZ plane (positive Y, negative Z)
    SOUTH_UP,    // Diagonal movement in the YZ plane (negative Y, positive Z)
    SOUTH_DOWN,  // Diagonal movement in the YZ plane (negative Y and Z)
    EAST_UP,     // Diagonal movement in the XZ plane (positive X and Z)
    EAST_DOWN,   // Diagonal movement in the XZ plane (positive X, negative Z)
    WEST_UP,     // Diagonal movement in the XZ plane (negative X, positive Z)
    WEST_DOWN,   // Diagonal movement in the XZ plane (negative X and Z)
    NONE         // No direction (same location or invalid movement)
};

// Function to calculate the direction between two locations in 3D space
Direction3D getDirection3D(int from, int to, const Instance& instance);
bool areDirectionsOpposite3D(Direction3D dir1, Direction3D dir2);
int manhattanDistance3D(int loc1, int loc2, const Instance& instance);
