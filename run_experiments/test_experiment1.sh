#!/bin/bash

# Test script for Experiment 1
# Runs a small subset to verify the setup works correctly

echo "=== Testing Experiment 1 Setup ==="
echo "Timestamp: $(date)"
echo ""

# Configuration for testing
OBSTACLE_DENSITIES=("0pct" "10pct")  # Just test 2 densities
AGENT_COUNTS=(100 200)               # Just test 2 agent counts
SCENARIOS=(0 1)                      # Just test 2 scenarios
TIME_LIMIT=60                        # Shorter time limit for testing
OUTPUT_DIR="run_experiments/test_results"
RESULTS_FILE="${OUTPUT_DIR}/test_results.csv"

# Create output directory
mkdir -p "${OUTPUT_DIR}"

# Initialize results file with header
echo "Obstacle_Density,Agent_Count,Scenario,Success_Rate,Successful_Agents,Total_Agents,Runtime,Initial_Cost,Timestamp" > "${RESULTS_FILE}"

echo "Test results will be saved to: ${RESULTS_FILE}"
echo ""

# Function to extract metrics from output
extract_metrics() {
    local output="$1"
    local success_rate=$(echo "$output" | grep -o "success rate: [0-9.]*%" | grep -o "[0-9.]*")
    local successful_agents=$(echo "$output" | grep -o "Planning result: [0-9]*/[0-9]*" | cut -d':' -f2 | cut -d'/' -f1 | tr -d ' ')
    local total_agents=$(echo "$output" | grep -o "Planning result: [0-9]*/[0-9]*" | cut -d'/' -f2 | cut -d' ' -f1)
    local runtime=$(echo "$output" | grep -o "runtime = [0-9.]*" | grep -o "[0-9.]*")
    local initial_cost=$(echo "$output" | grep -o "Initial solution cost = [0-9]*" | grep -o "[0-9]*")
    
    echo "${success_rate:-0},${successful_agents:-0},${total_agents:-0},${runtime:-0},${initial_cost:-0}"
}

# Test experiment loop
total_runs=0
completed_runs=0

# Calculate total number of runs
for density in "${OBSTACLE_DENSITIES[@]}"; do
    for agents in "${AGENT_COUNTS[@]}"; do
        for scenario in "${SCENARIOS[@]}"; do
            ((total_runs++))
        done
    done
done

echo "Total test runs: ${total_runs}"
echo ""

# Run test experiments
for density in "${OBSTACLE_DENSITIES[@]}"; do
    echo "=== Testing Obstacle Density: ${density} ==="
    
    for agents in "${AGENT_COUNTS[@]}"; do
        echo "  Testing ${agents} agents..."
        
        for scenario in "${SCENARIOS[@]}"; do
            ((completed_runs++))
            
            # Progress indicator
            progress=$((completed_runs * 100 / total_runs))
            echo -n "    Scenario ${scenario} [${completed_runs}/${total_runs}, ${progress}%]... "
            
            # Run the experiment
            map_file="experiment1/obstacles_${density}/environment.3dmap"
            scenario_file="experiment1/obstacles_${density}/scenario_${scenario}.3dscen"
            output_prefix="${OUTPUT_DIR}/temp_${density}_${agents}_${scenario}"
            
            # Check if files exist
            if [[ ! -f "$map_file" ]] || [[ ! -f "$scenario_file" ]]; then
                echo "SKIP (files not found)"
                echo "${density},${agents},${scenario},0,0,0,0,0,$(date)" >> "${RESULTS_FILE}"
                continue
            fi
            
            # Run the planner
            start_time=$(date +%s.%N)
            output=$(./preflight_plan \
                -m "$map_file" \
                -a "$scenario_file" \
                -o "$output_prefix" \
                -k "$agents" \
                -t "$TIME_LIMIT" \
                --outputPaths="${output_prefix}_paths.txt" \
                --seed=42 \
                --deliveryWaitTime=10 \
                --roundTrip=True \
                --initLNS=false \
                --screen=1 2>&1)
            end_time=$(date +%s.%N)
            
            # Extract metrics
            metrics=$(extract_metrics "$output")
            timestamp=$(date)
            
            # Save results
            echo "${density},${agents},${scenario},${metrics},${timestamp}" >> "${RESULTS_FILE}"
            
            # Clean up temporary files
            rm -f "${output_prefix}"* 2>/dev/null
            
            echo "DONE"
            
            # Show some output for debugging
            if [[ $completed_runs -le 2 ]]; then
                echo "    Sample output:"
                echo "$output" | grep -E "(Planning result|runtime|Initial solution cost)" | head -3 | sed 's/^/      /'
            fi
        done
        
        echo "  Completed ${agents} agents for ${density} obstacles"
    done
    
    echo "Completed all tests for ${density} obstacles"
    echo ""
done

echo "=== Test Complete ==="
echo "Total test runs completed: ${completed_runs}"
echo "Test results saved to: ${RESULTS_FILE}"
echo "End timestamp: $(date)"

# Display test results
echo ""
echo "=== Test Results ==="
echo "Results from test run:"
tail -n +2 "${RESULTS_FILE}" | while IFS=',' read -r density agents scenario success_rate successful_agents total_agents runtime initial_cost timestamp; do
    echo "  ${density} obstacles, ${agents} agents, scenario ${scenario}: ${success_rate}% success (${successful_agents}/${total_agents} agents, ${runtime}s runtime)"
done

echo ""
echo "Test completed successfully! Ready to run full experiment." 