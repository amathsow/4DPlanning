#include <boost/program_options.hpp>
#include <boost/tokenizer.hpp>
#include "LNS.h"
#include "UAV_CBS.h"
#include "PIBT/pibt.h"
#include <unordered_set>

/* Main function */
int main(int argc, char** argv)
{
	namespace po = boost::program_options;
	// Declare the supported options.
	po::options_description desc("Allowed options");
	desc.add_options()
		("help", "produce help message")
		("map,m", po::value<std::string>()->required(), "input file for map")
		("agents,a", po::value<std::string>()->required(), "input file for agents")
		("agentNum,k", po::value<int>()->default_value(0), "number of agents")
        ("output,o", po::value<std::string>(), "output file name (no extension)")
        ("outputPaths", po::value<std::string>(), "output file for paths")
        ("cutoffTime,t", po::value<double>()->default_value(7200), "cutoff time (seconds)")
		("screen,s", po::value<int>()->default_value(1),
		        "screen option (0: none; 1: LNS results; 2:LNS detailed results; 3:MAPF detailed results)")
		("stats", po::value<std::string>(), "output stats file")
        ("banditAlgo", po::value<std::string>()->default_value("AlphaUCB"), "Bandit algorithm for Adaptive LNS (Random, Roulette, UCB1, AlphaUCB, EpsilonGreedy,Thompson)")

		// solver
		("solver", po::value<std::string>()->default_value("LNS"), "solver (LNS, A-BCBS, A-EECBS, UAV-CBS, UAV-ECBS)")
		("sipp", po::value<bool>()->default_value(true), "Use SIPP as the single-agent solver")
		("seed", po::value<int>()->default_value(0), "Random seed")

        // Round-trip delivery parameters
        ("roundTrip", po::value<bool>()->default_value(true), "Enable round-trip delivery planning")
        ("deliveryWaitTime", po::value<double>()->default_value(300.0), "Delivery wait time in timesteps (default: 300 = 5 minutes)")
        
        // Direction-based pruning parameter
        ("enablePruning", po::value<bool>()->default_value(true), "Enable direction-based neighbor pruning in SIPP")

        // params for LNS
        ("initLNS", po::value<bool>()->default_value(true),
             "use LNS to find initial solutions if the initial solver fails")
        ("neighborSize", po::value<int>()->default_value(10), "Size of the neighborhood")
        ("neighborCandidateSizes", po::value<int>()->default_value(1), "Number of possible neighborhood sizes (bandit adaptation)")
        ("maxIterations", po::value<int>()->default_value(0), "maximum number of iterations")
        ("alphaUCB", po::value<double>()->default_value(10000), "parameter alpha of UCB")
        ("initialEpsilon", po::value<double>()->default_value(0.5), "Initial epsilon greedy")
        ("lambdaDecay", po::value<double>()->default_value(5), "lambda decay for epsilon greedy")
        ("decayWindow", po::value<double>()->default_value(100), "sliding window for non stationary environment")
        ("initAlgo", po::value<std::string>()->default_value("PP"),
                "MAPF algorithm for finding the initial solution (PP, PPS, PIBT, winPIBT)")
        ("replanAlgo", po::value<std::string>()->default_value("PP"),
                "MAPF algorithm for replanning (EECBS, CBS, PP, PPS,PIBT, winPIBT)")
        ("destroyStrategy", po::value<std::string>()->default_value("Adaptive"),
                "Heuristics for finding subgroups (Random, RandomWalk, Hotspots, Intersection, Adaptive)")
        ("pibtWindow", po::value<int>()->default_value(5),
             "window size for winPIBT")
        ("winPibtSoftmode", po::value<bool>()->default_value(true),
             "winPIBT soft mode")

         // params for initLNS
         ("initDestroyStrategy", po::value<std::string>()->default_value("Collision"),
          "Heuristics for finding subgroups (Target, Collision, Random, Adaptive)")
         
         // params for UAV-ECBS
         ("suboptimalityBound", po::value<double>()->default_value(1.0), "ECBS suboptimality bound (w)")
         ("focalSearch", po::value<bool>()->default_value(false), "Enable focal search in ECBS")
		;

	po::variables_map vm;
	po::store(po::parse_command_line(argc, argv, desc), vm);

	if (vm.count("help")) {
		std::cout << desc << std::endl;
		return 1;
	}
	po::notify(vm);

	// Validate banditAlgo
	std::unordered_set<std::string> valid_bandit_algos = {
	    "Random", "Roulette", "UCB1", "AlphaUCB", "EpsilonGreedy", "Thompson"
	};
	std::string bandit_algo = vm["banditAlgo"].as<std::string>();
	if (valid_bandit_algos.find(bandit_algo) == valid_bandit_algos.end()) {
	    std::cerr << "Invalid bandit algorithm: " << bandit_algo << std::endl;
	    return -1;
	}

	PIBTPPS_option pipp_option;
	pipp_option.windowSize = vm["pibtWindow"].as<int>();
	pipp_option.winPIBTSoft = vm["winPibtSoftmode"].as<bool>();

	srand(static_cast<int>(time(0)));

	Instance instance(vm["map"].as<std::string>(), vm["agents"].as<std::string>(), vm["agentNum"].as<int>());
	double time_limit = vm["cutoffTime"].as<double>();
	int screen = vm["screen"].as<int>();
	srand(vm["seed"].as<int>());

	if (vm["solver"].as<std::string>() == "LNS")
	{
	    LNS lns(instance, time_limit,
	            vm["initAlgo"].as<std::string>(),
	            vm["replanAlgo"].as<std::string>(),
	            vm["destroyStrategy"].as<std::string>(),
	            vm["neighborSize"].as<int>(),
	            vm["maxIterations"].as<int>(),
	            vm["initLNS"].as<bool>(),
	            vm["initDestroyStrategy"].as<std::string>(),
	            vm["sipp"].as<bool>(),
	            screen, pipp_option, vm["banditAlgo"].as<std::string>(),
	            vm["neighborCandidateSizes"].as<int>(),
	            vm["alphaUCB"].as<double>(),  
	            vm["initialEpsilon"].as<double>(),
	            vm["lambdaDecay"].as<double>(),
	            vm["decayWindow"].as<double>(),
	            vm["roundTrip"].as<bool>(),
	            vm["deliveryWaitTime"].as<double>(),
	            vm["enablePruning"].as<bool>());
	    bool succ = lns.run();
	    if (succ)
	    {
	        lns.validateSolution();
	        if (vm.count("outputPaths"))
	            lns.writePathsToFile(vm["outputPaths"].as<std::string>());
	    }
	    if (vm.count("output"))
	        lns.writeResultToFile(vm["output"].as<std::string>());
	    if (vm.count("stats"))
	        lns.writeIterStatsToFile(vm["stats"].as<std::string>());
	}
	else if (vm["solver"].as<std::string>() == "UAV-CBS" || vm["solver"].as<std::string>() == "UAV-ECBS")
	{
	    // Create UAV agents from instance
	    vector<UAVAgent> uav_agents;
	    for (int i = 0; i < instance.getDefaultNumberOfAgents(); i++) {
	        double radius = instance.getAgentRadius(i);
	        double speed = instance.getAgentSpeed(i);
	        double start_time = instance.getAgentStartTime(i);
	        int start_loc = instance.getStarts()[i];
	        int goal_loc = instance.getGoals()[i];
	        bool round_trip = vm["roundTrip"].as<bool>();
	        double wait_time = vm["deliveryWaitTime"].as<double>();
	        
	        uav_agents.emplace_back(i, radius, speed, start_time, start_loc, goal_loc, 
	                               instance, round_trip, wait_time);
	    }
	    
	    // Configure CBS or ECBS mode
	    bool use_ecbs = (vm["solver"].as<std::string>() == "UAV-ECBS");
	    double w = vm["suboptimalityBound"].as<double>();
	    bool focal_search = vm["focalSearch"].as<bool>();
	    bool enable_pruning = vm["enablePruning"].as<bool>();
	    
	    UAV_CBS uav_cbs(instance, uav_agents, time_limit, screen, use_ecbs, w, focal_search, enable_pruning);
	    bool succ = uav_cbs.solve();
	    
	    std::string solver_name = use_ecbs ? "UAV-ECBS" : "UAV-CBS";
	    
	        if (succ) {
        cout << solver_name << " found solution!" << endl;
        uav_cbs.printSolution();
        if (vm.count("output")) {
            uav_cbs.writeSolutionToFile(vm["output"].as<std::string>() + "-" + solver_name + ".csv");
            uav_cbs.writeResultToFile(vm["output"].as<std::string>(), true);  // Success
        }
    } else {
        cout << solver_name << " failed to find solution" << endl;
        if (vm.count("output")) {
            uav_cbs.writeResultToFile(vm["output"].as<std::string>(), false);  // Failure
        }
    }
	}
	else
	{
	    std::cerr << "Solver " << vm["solver"].as<std::string>() << " does not exist!" << std::endl;
	    exit(-1);
	}
	return 0;
}
