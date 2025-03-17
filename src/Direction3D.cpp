#include "Direction3D.h"
#include "Instance.h"
#include <cmath>

// Function to calculate the direction between two locations in 3D space
Direction3D getDirection3D(int from, int to, const Instance& instance) {
    int dx = instance.getColCoordinate(to) - instance.getColCoordinate(from);
    int dy = instance.getRowCoordinate(to) - instance.getRowCoordinate(from);
    int dz = instance.getDepthCoordinate(to) - instance.getDepthCoordinate(from);

    if (dx > 0 && dy == 0 && dz == 0) return EAST;
    if (dx < 0 && dy == 0 && dz == 0) return WEST;
    if (dy > 0 && dx == 0 && dz == 0) return NORTH;
    if (dy < 0 && dx == 0 && dz == 0) return SOUTH;
    if (dz > 0 && dx == 0 && dy == 0) return UP;
    if (dz < 0 && dx == 0 && dy == 0) return DOWN;

    if (dx > 0 && dy > 0 && dz == 0) return NORTH_EAST;
    if (dx < 0 && dy > 0 && dz == 0) return NORTH_WEST;
    if (dx > 0 && dy < 0 && dz == 0) return SOUTH_EAST;
    if (dx < 0 && dy < 0 && dz == 0) return SOUTH_WEST;

    if (dx > 0 && dz > 0 && dy == 0) return EAST_UP;
    if (dx < 0 && dz > 0 && dy == 0) return WEST_UP;
    if (dx > 0 && dz < 0 && dy == 0) return EAST_DOWN;
    if (dx < 0 && dz < 0 && dy == 0) return WEST_DOWN;

    if (dy > 0 && dz > 0 && dx == 0) return NORTH_UP;
    if (dy < 0 && dz > 0 && dx == 0) return SOUTH_UP;
    if (dy > 0 && dz < 0 && dx == 0) return NORTH_DOWN;
    if (dy < 0 && dz < 0 && dx == 0) return SOUTH_DOWN;

    return NONE;
}

// Function to check if two directions are opposite
bool areDirectionsOpposite3D(Direction3D dir1, Direction3D dir2) {
    return (dir1 == NORTH && dir2 == SOUTH) || (dir1 == SOUTH && dir2 == NORTH) ||
           (dir1 == EAST && dir2 == WEST) || (dir1 == WEST && dir2 == EAST) ||
           (dir1 == UP && dir2 == DOWN) || (dir1 == DOWN && dir2 == UP) ||
           (dir1 == NORTH_EAST && dir2 == SOUTH_WEST) || (dir1 == SOUTH_WEST && dir2 == NORTH_EAST) ||
           (dir1 == NORTH_WEST && dir2 == SOUTH_EAST) || (dir1 == SOUTH_EAST && dir2 == NORTH_WEST) ||
           (dir1 == NORTH_UP && dir2 == SOUTH_DOWN) || (dir1 == SOUTH_DOWN && dir2 == NORTH_UP) ||
           (dir1 == NORTH_DOWN && dir2 == SOUTH_UP) || (dir1 == SOUTH_UP && dir2 == NORTH_DOWN) ||
           (dir1 == EAST_UP && dir2 == WEST_DOWN) || (dir1 == WEST_DOWN && dir2 == EAST_UP) ||
           (dir1 == EAST_DOWN && dir2 == WEST_UP) || (dir1 == WEST_UP && dir2 == EAST_DOWN);
}

// Function to calculate the Manhattan distance between two locations in 3D space
int manhattanDistance3D(int loc1, int loc2, const Instance& instance) {
    return std::abs(instance.getRowCoordinate(loc1) - instance.getRowCoordinate(loc2)) +
           std::abs(instance.getColCoordinate(loc1) - instance.getColCoordinate(loc2)) +
           std::abs(instance.getDepthCoordinate(loc1) - instance.getDepthCoordinate(loc2));
}
