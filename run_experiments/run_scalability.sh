#!/bin/bash

# Experiment 2: Scalability Evaluation
# Compare PP with pruning, DTAPP-IICR with pruning (initLNS=true), CBS, and ECBS
# Test scalability with 5% and 10% obstacles for agent counts: 10, 50, 100, 500, 1000
# Cost/Runtime calculation:
#   - CBS/ECBS: Plan round-trip directly
#   - PP/DTAPP: Plan one-way, then cost = outbound_cost * 2 + delivery_time, runtime = runtime * 2

echo "=== Experiment 2: Scalability Evaluation ==="
echo "Testing: PP_withPruning, DTAPP-IICR_withPruning, CBS, ECBS"
echo "Agent counts: 10"
echo "Obstacle densities: 5%, 10%"
echo "Timestamp: $(date)"
echo ""

# Configuration
OBSTACLE_DENSITIES=("5pct" "10pct")
# AGENT_COUNTS=(10 50 100 500 1000)
# SCENARIOS=(0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19)  # 20 scenarios
AGENT_COUNTS=(10 20 50 100 500 1000)  # Testing with 10 and 50 agents
SCENARIOS=(0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19)  # 20 scenarios
# AGENT_COUNTS=(10 50 100 500 1000)
# SCENARIOS=(0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19)  # 20 scenarios

TIME_LIMIT=480 # 8 minutes
SEED=0
OUTPUT_DIR="scalability_results"
RESULTS_FILE="${OUTPUT_DIR}/scalability_results.csv"
SUMMARY_FILE="${OUTPUT_DIR}/scalability_summary.csv"

# Algorithm configurations
declare -A CONFIGS
CONFIGS["PP_WithPruning"]="--solver LNS --initLNS false --enablePruning true --deliveryWaitTime 10 --roundTrip false"
CONFIGS["DTAPP_IICR_WithPruning"]="--solver LNS --initLNS true --enablePruning true --deliveryWaitTime 10 --roundTrip false"
CONFIGS["CBS"]="--solver UAV-CBS --roundTrip true --deliveryWaitTime 10"
CONFIGS["ECBS"]="--solver UAV-ECBS --suboptimalityBound 2 --focalSearch true  --roundTrip true --deliveryWaitTime 10"

# Solver types for cost/runtime calculation
declare -A SOLVER_TYPES
SOLVER_TYPES["PP_WithPruning"]="LNS"
SOLVER_TYPES["DTAPP_IICR_WithPruning"]="LNS"
SOLVER_TYPES["CBS"]="CBS"
SOLVER_TYPES["ECBS"]="CBS"

# Initialize results file with header (will be created when we change directories)

echo "Results will be saved to: ${RESULTS_FILE}"
echo "Summary will be saved to: ${SUMMARY_FILE}"
echo ""
echo "Testing ${#OBSTACLE_DENSITIES[@]} obstacle densities × ${#AGENT_COUNTS[@]} agent counts × ${#SCENARIOS[@]} scenarios × ${#CONFIGS[@]} algorithms"
echo "Total runs: $((${#OBSTACLE_DENSITIES[@]} * ${#AGENT_COUNTS[@]} * ${#SCENARIOS[@]} * ${#CONFIGS[@]}))"
echo ""

# Function to extract first N agents from scenario file
extract_agents() {
    local scenario_file="$1"
    local num_agents="$2"
    local temp_file="$3"
    
    # Read header
    head -n 1 "$scenario_file" > "$temp_file"
    
    # Write number of agents
    echo "$num_agents" >> "$temp_file"
    
    # Extract first N agents (skip first 2 lines, take N agents)
    tail -n +3 "$scenario_file" | head -n "$num_agents" >> "$temp_file"
}

# Function to run a single experiment
run_experiment() {
    local density="$1"
    local agent_count="$2"
    local scenario="$3"
    local algorithm="$4"
    local config="$5"
    
    # Change to project root directory for running experiments
    local original_dir=$(pwd)
    cd "$(dirname "$0")/.." 2>/dev/null || cd ..
    
    # Create output directory (back in run_experiments)
    cd "$original_dir"
    mkdir -p "${OUTPUT_DIR}"
    
    # Initialize results file with header (only on first call)
    if [[ ! -f "${RESULTS_FILE}" ]]; then
        echo "Obstacle_Density,Agent_Count,Scenario,Algorithm,Success,Runtime,Cost,Nodes_Expanded,Planned_Agents,Success_Rate,Timestamp" > "${RESULTS_FILE}"
    fi
    
    # Go back to project root for running the experiment
    cd "$(dirname "$0")/.." 2>/dev/null || cd ..
    
    local map_file="experiment2/obstacles_${density}/environment.3dmap"
    local scenario_file="experiment2/obstacles_${density}/scenario_${scenario}.3dscen"
    local temp_scenario_file="/tmp/temp_scenario_${agent_count}_${scenario}_${algorithm}.3dscen"
    
    # Check if files exist
    if [[ ! -f "$map_file" || ! -f "$scenario_file" ]]; then
        echo "ERROR: Missing files - map: $map_file, scenario: $scenario_file"
        echo "Current directory: $(pwd)"
        cd "$original_dir"
        return 1
    fi
    
    # Extract specified number of agents
    extract_agents "$scenario_file" "$agent_count" "$temp_scenario_file"
    
    echo "Running: $algorithm with $agent_count agents (density=${density}, scenario=${scenario})"
    
    # Run the experiment
    local start_time=$(date +%s)
    timeout ${TIME_LIMIT} ./preflight_plan \
        -m "$map_file" \
        -a "$temp_scenario_file" \
        -k $agent_count \
        ${config} \
        --seed $SEED \
        -t $TIME_LIMIT \
        --screen 1 \
        > "/tmp/output_${agent_count}_${scenario}_${algorithm}.log" 2>&1
    
    local exit_code=$?
    local end_time=$(date +%s)
    local runtime=$((end_time - start_time))
    
    # Parse results
    local success=0
    local cost=0
    local nodes_expanded=0
    local planned_agents=0
    local success_rate=0
    local solver_type="${SOLVER_TYPES[$algorithm]}"
    
    if [[ $exit_code -eq 0 ]]; then
        # Check for failure messages in output (CBS/ECBS can exit with code 0 but still fail)
        local log_file="/tmp/output_${agent_count}_${scenario}_${algorithm}.log"
        
        if [[ -f "$log_file" ]] && ! grep -q "failed to find solution\|Failed to process\|UAV-CBS failed\|UAV-ECBS failed" "$log_file"; then
            success=1
            # Extract metrics from log file
            # Extract cost (handle different output formats)
            # For LNS: "solution cost = 290" or "Initial solution cost = 290"
            # For CBS/ECBS: other patterns
            cost=$(grep -E "solution cost =|Total cost:|Solution cost:" "$log_file" | tail -1 | grep -oE '[0-9]+\.?[0-9]*' | head -1)
            [[ -z "$cost" ]] && cost=0
            
            # Apply cost adjustment for LNS solvers (PP/DTAPP)
            if [[ "$solver_type" == "LNS" ]]; then
                # For PP/DTAPP: cost = outbound_cost * 2 + delivery_wait_time
                local delivery_wait_time=10  # From config
                cost=$(echo "scale=2; $cost * 2 + $delivery_wait_time" | bc -l)
            fi
            
            # Extract nodes expanded
            nodes_expanded=$(grep -E "Nodes expanded:" "$log_file" | grep -oE '[0-9]+' | tail -1)
            [[ -z "$nodes_expanded" ]] && nodes_expanded=0
            
            # Count planned agents (agents with valid paths)
            planned_agents=$(grep -c "Agent [0-9]* path length:" "$log_file")
            [[ -z "$planned_agents" ]] && planned_agents=0
            
            # Calculate success rate
            if [[ $agent_count -gt 0 ]]; then
                success_rate=$(echo "scale=4; $planned_agents / $agent_count" | bc -l)
            fi
        fi
    else
        # Timeout or failure
        runtime=$TIME_LIMIT
        echo "  TIMEOUT/FAILURE after ${TIME_LIMIT}s"
    fi
    
    # Apply runtime adjustment for LNS solvers (PP/DTAPP)
    if [[ "$solver_type" == "LNS" ]]; then
        # For PP/DTAPP: runtime = runtime * 2 (for round-trip)
        runtime=$(echo "scale=2; $runtime * 2" | bc -l)
    fi
    
    # Clean up temporary files
    rm -f "$temp_scenario_file" "/tmp/output_${agent_count}_${scenario}_${algorithm}.log"
    
    # Record results (write from original directory)
    local timestamp=$(date '+%Y-%m-%d %H:%M:%S')
    cd "$original_dir"
    echo "${density},${agent_count},${scenario},${algorithm},${success},${runtime},${cost},${nodes_expanded},${planned_agents},${success_rate},${timestamp}" >> "${RESULTS_FILE}"
    cd "$(dirname "$0")/.." 2>/dev/null || cd ..
    
    echo "  Result: Success=$success, Runtime=${runtime}s, Cost=$cost, Planned=${planned_agents}/${agent_count} (${success_rate})"
    
    # Return to original directory
    cd "$original_dir"
}

# Main execution loop
total_runs=0
completed_runs=0

for density in "${OBSTACLE_DENSITIES[@]}"; do
    echo ""
    echo "=== Testing obstacle density: ${density} ==="
    
    for agent_count in "${AGENT_COUNTS[@]}"; do
        echo ""
        echo "--- Testing ${agent_count} agents ---"
        
        for scenario in "${SCENARIOS[@]}"; do
            for algorithm in "${!CONFIGS[@]}"; do
                total_runs=$((total_runs + 1))
                
                echo -n "[$completed_runs/$total_runs] "
                run_experiment "$density" "$agent_count" "$scenario" "$algorithm" "${CONFIGS[$algorithm]}"
                
                completed_runs=$((completed_runs + 1))
                
                # Progress update every 4 runs
                if [[ $((completed_runs % 4)) -eq 0 ]]; then
                    echo ""
                    echo "Progress: $completed_runs/$total_runs completed ($(echo "scale=1; $completed_runs * 100 / $total_runs" | bc -l)%)"
                    echo ""
                fi
            done
        done
    done
done

echo ""
echo "=== Generating Summary ==="

# Generate summary statistics (from run_experiments directory)
python3 - << 'EOF'
import pandas as pd
import numpy as np

# Read results
df = pd.read_csv('scalability_results/scalability_results.csv')

# Calculate summary statistics
summary_data = []

for density in df['Obstacle_Density'].unique():
    for agent_count in df['Agent_Count'].unique():
        for algorithm in df['Algorithm'].unique():
            subset = df[(df['Obstacle_Density'] == density) & 
                       (df['Agent_Count'] == agent_count) & 
                       (df['Algorithm'] == algorithm)]
            
            if len(subset) > 0:
                success_rate = subset['Success'].mean() * 100
                avg_runtime = subset['Runtime'].mean()
                avg_cost = subset[subset['Success'] == 1]['Cost'].mean() if subset['Success'].sum() > 0 else 0
                avg_planned = subset['Planned_Agents'].mean()
                avg_success_rate = subset['Success_Rate'].mean() * 100
                
                summary_data.append({
                    'Obstacle_Density': density,
                    'Agent_Count': agent_count,
                    'Algorithm': algorithm,
                    'Success_Rate_Pct': success_rate,
                    'Avg_Runtime': avg_runtime,
                    'Avg_Cost': avg_cost,
                    'Avg_Planned_Agents': avg_planned,
                    'Avg_Agent_Success_Rate_Pct': avg_success_rate,
                    'Total_Scenarios': len(subset)
                })

# Save summary
summary_df = pd.DataFrame(summary_data)
summary_df.to_csv('scalability_results/scalability_summary.csv', index=False)

print("Summary statistics saved to scalability_summary.csv")
print("\nOverall Results:")
print(summary_df.groupby(['Algorithm', 'Agent_Count']).agg({
    'Success_Rate_Pct': 'mean',
    'Avg_Runtime': 'mean',
    'Avg_Cost': 'mean'
}).round(2))
EOF

echo ""
echo "=== Experiment 2 Complete ==="
echo "Total runs completed: $completed_runs"
echo "Results saved to: ${RESULTS_FILE}"
echo "Summary saved to: ${SUMMARY_FILE}"
echo "Timestamp: $(date)" 