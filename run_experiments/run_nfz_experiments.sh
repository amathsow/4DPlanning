#!/bin/bash

# NFZ Experiments Script
# Experiment 3A: Success Rate vs NFZ Count (50 agents, 4 algorithms)
# Experiment 3B: Runtime vs NFZ Count (1000 agents, DTAPP-IICR only)

set -e  # Exit on any error

# Configuration
# Get script directory and set paths relative to project root
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
EXECUTABLE="$PROJECT_ROOT/preflight_plan"
NFZ_SCENARIOS_DIR="$PROJECT_ROOT/experiment3/obstacles_5pct"  # Use 5% obstacles as requested
RESULTS_DIR="$SCRIPT_DIR/nfz_results"
# Time limits for different experiments
TIME_LIMIT_3A=600  # Experiment 3A: 100 agents, 420 seconds (7 minutes)
TIME_LIMIT_3B=900  # Experiment 3B: 1000 agents, 900 seconds (15 minutes)

# Create results directory
mkdir -p "$RESULTS_DIR"

# Initialize results files
RESULTS_FILE="$RESULTS_DIR/nfz_results.csv"
SUMMARY_FILE="$RESULTS_DIR/nfz_summary.csv"

# CSV headers
echo "Experiment,NFZ_Count,Agent_Count,Algorithm,Instance,Success,Cost,Runtime,Planned_Agents" > "$RESULTS_FILE"
echo "Experiment,NFZ_Count,Agent_Count,Algorithm,Success_Rate,Avg_Cost,Avg_Runtime,Total_Instances" > "$SUMMARY_FILE"

# Algorithm configurations for Experiment 3A (Success Rate vs NFZ Count)
# PP uses --initLNS false, DTAPP-IICR uses --initLNS true
declare -A CONFIGS_3A
CONFIGS_3A["PP_WithPruning"]="--solver LNS --enablePruning true --roundTrip true --deliveryWaitTime 10 --initLNS false"
CONFIGS_3A["PP_NoPruning"]="--solver LNS --enablePruning false --roundTrip true --deliveryWaitTime 10 --initLNS false"
CONFIGS_3A["DTAPP_IICR_WithPruning"]="--solver LNS --enablePruning true --roundTrip true --deliveryWaitTime 10 --initLNS true"
CONFIGS_3A["DTAPP_IICR_NoPruning"]="--solver LNS --enablePruning false --roundTrip true --deliveryWaitTime 10 --initLNS true"

# Algorithm configuration for Experiment 3B (Runtime vs NFZ Count)
declare -A CONFIGS_3B
CONFIGS_3B["DTAPP_IICR_NoPruning"]="--solver LNS --enablePruning false --roundTrip true --deliveryWaitTime 10 --initLNS true"
CONFIGS_3B["DTAPP_IICR_WithPruning"]="--solver LNS --enablePruning true --roundTrip true --deliveryWaitTime 10 --initLNS true"

# NFZ counts to test
NFZ_COUNTS=(1 2 4)

# Function to run a single experiment instance
run_instance() {
    local experiment=$1
    local nfz_count=$2
    local agent_count=$3
    local algorithm=$4
    local config=$5
    local map_file=$6
    local scenario_file=$7
    local instance_num=$8
    local time_limit=$9
    
    echo "Running $experiment: $algorithm with $agent_count agents, $nfz_count NFZs, instance $instance_num"
    
    # Create log file
    local log_file="$RESULTS_DIR/${experiment}_${algorithm}_${agent_count}agents_${nfz_count}nfz_instance${instance_num}.log"
    
    # Run the solver with timeout
    local start_time=$(date +%s.%N)
    local success=0
    local cost=0
    local planned_agents=0
    local runtime=0
    
    # Change to project root directory for execution
    cd "$PROJECT_ROOT"
    
    if timeout $time_limit "$EXECUTABLE" \
        $config \
        -m "$map_file" \
        -a "$scenario_file" \
        -k $agent_count \
        -t $time_limit \
        -o "$RESULTS_DIR/temp_output" \
        > "$log_file" 2>&1; then
        
        # Calculate runtime
        local end_time=$(date +%s.%N)
        runtime=$(echo "$end_time - $start_time" | bc -l)
        
        # Check for failure messages in log
        if grep -q -E "(failed to find solution|Failed to process|No solution found|TIMEOUT)" "$log_file"; then
            success=0
            cost=0
            planned_agents=0
        else
            # Extract cost (handle different output formats)
            # For LNS: "Initial solution cost = 4597" 
            cost=$(grep -E "Initial solution cost =|solution cost =" "$log_file" | tail -1 | grep -oE '[0-9]+\.?[0-9]*' | head -1)
            [[ -z "$cost" ]] && cost=0
            
            # Extract planned agents from different output formats
            # For PP: "37/100 agents planned successfully"
            planned_agents=$(grep -o "[0-9]*/[0-9]* agents planned successfully" "$log_file" | tail -1 | cut -d'/' -f1)
            
            # For DTAPP/LNS: if colliding pairs = 0, all agents are planned
            if [[ -z "$planned_agents" ]] && grep -q "colliding pairs = 0" "$log_file"; then
                planned_agents=$agent_count
            fi
            
            [[ -z "$planned_agents" ]] && planned_agents=0
            
            # SUCCESS IS ONLY TRUE IF ALL AGENTS WERE PLANNED
            if [[ -z "$cost" || "$cost" == "0" || "$planned_agents" != "$agent_count" ]]; then
                success=0
            else
                success=1
            fi
        fi
    else
        # Timeout or crash
        local end_time=$(date +%s.%N)
        runtime=$(echo "$end_time - $start_time" | bc -l)
        success=0
        cost=0
        planned_agents=0
        echo "TIMEOUT or CRASH" >> "$log_file"
    fi
    
    # Note: Round-trip cost and runtime are already handled by --roundTrip true flag
    
    # Write to results file
    echo "$experiment,$nfz_count,$agent_count,$algorithm,$instance_num,$success,$cost,$runtime,$planned_agents" >> "$RESULTS_FILE"
    
    # Clean up temp files
    rm -f "$RESULTS_DIR/temp_output"*
    
    echo "  Result: Success=$success, Cost=$cost, Runtime=${runtime}s, Planned=$planned_agents"
}

# Function to calculate summary statistics
calculate_summary() {
    local experiment=$1
    local nfz_count=$2
    local agent_count=$3
    local algorithm=$4
    
    echo "Calculating summary for $experiment: $algorithm with $agent_count agents, $nfz_count NFZs"
    
    # Extract data for this configuration
    local temp_data=$(grep "^$experiment,$nfz_count,$agent_count,$algorithm," "$RESULTS_FILE")
    
    if [[ -z "$temp_data" ]]; then
        echo "No data found for $experiment,$nfz_count,$agent_count,$algorithm"
        return
    fi
    
    # Calculate statistics
    local total_instances=$(echo "$temp_data" | wc -l)
    local successful_instances=$(echo "$temp_data" | awk -F',' '$6==1' | wc -l)
    local success_rate=$(echo "scale=2; $successful_instances * 100 / $total_instances" | bc -l)
    
    # Calculate average cost (only for successful instances with cost > 0)
    local avg_cost=$(echo "$temp_data" | awk -F',' '$6==1 && $7>0 {sum+=$7; count++} END {if(count>0) printf "%.2f", sum/count; else print "0"}')
    
    # Calculate average runtime (all instances)
    local avg_runtime=$(echo "$temp_data" | awk -F',' '{sum+=$8; count++} END {if(count>0) printf "%.2f", sum/count; else print "0"}')
    
    # Write summary
    echo "$experiment,$nfz_count,$agent_count,$algorithm,$success_rate,$avg_cost,$avg_runtime,$total_instances" >> "$SUMMARY_FILE"
    
    echo "  Summary: Success Rate=${success_rate}%, Avg Cost=$avg_cost, Avg Runtime=${avg_runtime}s"
}

# Main execution
echo "=== NFZ Experiments Started ==="
echo "Results will be saved to: $RESULTS_DIR"
echo "Time limits: Experiment 3A (100 agents): ${TIME_LIMIT_3A}s, Experiment 3B (1000 agents): ${TIME_LIMIT_3B}s"
echo ""

# Check if executable exists
if [[ ! -f "$EXECUTABLE" ]]; then
    echo "Error: Executable not found at $EXECUTABLE"
    echo "Please compile the project first with 'make' in the root directory"
    exit 1
fi

# Check if NFZ scenarios exist
if [[ ! -d "$NFZ_SCENARIOS_DIR" ]]; then
    echo "Error: NFZ scenarios directory not found at $NFZ_SCENARIOS_DIR"
    echo "Please generate NFZ scenarios first using experiment3/generate_nfz_scenarios.py"
    exit 1
fi

# Experiment 3A: Success Rate vs NFZ Count (100 agents, 4 algorithms)
echo "=== Experiment 3A: Success Rate vs NFZ Count (100 agents) ==="
for nfz_count in "${NFZ_COUNTS[@]}"; do
    nfz_dir="$NFZ_SCENARIOS_DIR/nfz_$nfz_count"
    
    if [[ ! -d "$nfz_dir" ]]; then
        echo "Warning: NFZ directory not found: $nfz_dir"
        continue
    fi
    
    map_file="$nfz_dir/environment.3dmap"
    
    if [[ ! -f "$map_file" ]]; then
        echo "Warning: Map file not found: $map_file"
        continue
    fi
    
    echo "Testing NFZ count: $nfz_count"
    
    # Test all 4 algorithms
    for algorithm in "${!CONFIGS_3A[@]}"; do
        config="${CONFIGS_3A[$algorithm]}"
        
        echo "  Algorithm: $algorithm"
        
        # Run first 3 scenario instances for quick testing
        for instance in {0..19}; do
            scenario_file="$nfz_dir/scenario_$instance.3dscen"
            
            if [[ ! -f "$scenario_file" ]]; then
                echo "    Warning: Scenario file not found: $scenario_file"
                continue
            fi
            
            run_instance "3A" "$nfz_count" 100 "$algorithm" "$config" "$map_file" "$scenario_file" "$instance" "$TIME_LIMIT_3A"
        done
        
        # Calculate summary for this algorithm/NFZ combination
        calculate_summary "3A" "$nfz_count" 100 "$algorithm"
    done
    
    echo ""
done

# Experiment 3B: Runtime vs NFZ Count (1000 agents, DTAPP-IICR only)
echo "=== Experiment 3B: Runtime vs NFZ Count (1000 agents) ==="
for nfz_count in "${NFZ_COUNTS[@]}"; do
    nfz_dir="$NFZ_SCENARIOS_DIR/nfz_$nfz_count"
    
    if [[ ! -d "$nfz_dir" ]]; then
        echo "Warning: NFZ directory not found: $nfz_dir"
        continue
    fi
    
    map_file="$nfz_dir/environment.3dmap"
    
    if [[ ! -f "$map_file" ]]; then
        echo "Warning: Map file not found: $map_file"
        continue
    fi
    
    echo "Testing NFZ count: $nfz_count"
    
    # Test only DTAPP-IICR with pruning
    for algorithm in "${!CONFIGS_3B[@]}"; do
        config="${CONFIGS_3B[$algorithm]}"
        
        echo "  Algorithm: $algorithm (1000 agents)"
        
        # Run first 3 scenario instances for quick testing
        for instance in {0..19}; do
            scenario_file="$nfz_dir/scenario_$instance.3dscen"
            
            if [[ ! -f "$scenario_file" ]]; then
                echo "    Warning: Scenario file not found: $scenario_file"
                continue
            fi
            
            run_instance "3B" "$nfz_count" 1000 "$algorithm" "$config" "$map_file" "$scenario_file" "$instance" "$TIME_LIMIT_3B"
        done
        
        # Calculate summary for this algorithm/NFZ combination
        calculate_summary "3B" "$nfz_count" 1000 "$algorithm"
    done
    
    echo ""
done

echo "=== NFZ Experiments Complete ==="
echo "Results saved to:"
echo "  - Detailed results: $RESULTS_FILE"
echo "  - Summary statistics: $SUMMARY_FILE"
echo ""
echo "Next steps:"
echo "  1. Run 'python3 plot_nfz_results.py' to generate plots"
echo "  2. Check log files in $RESULTS_DIR/ for debugging if needed" 