#include "BasicLNS.h"

// Simplified constructor for DTAPP-IICR
BasicLNS::BasicLNS(const Instance& instance, double time_limit, int neighbor_size, int screen)
    : instance(instance), time_limit(time_limit), neighbor_size(neighbor_size), screen(screen)
{
    replan_time_limit = time_limit / 100;
}
