#!/bin/bash

# Parallel Urban Experiment Script for Experiment 4
# Runs 4 algorithms in parallel: PP, PP(W/O), DTAPP-IICR, DTAPP-IICR(W/O)
# Based on the working run_urban_exp.sh

set -e

# Configuration
PROJECT_ROOT="/home/amath/Documents/4DPlanning"
EXECUTABLE="$PROJECT_ROOT/preflight_plan"
SCENARIOS_BASE_DIR="$PROJECT_ROOT/experiment4"
OUTPUT_DIR="$PROJECT_ROOT/run_experiments/urban_results"
LOG_DIR="$OUTPUT_DIR/logs"
RESULTS_FILE="$OUTPUT_DIR/urban_experiment_results.csv"

# Algorithm configuration
SOLVER="LNS"
TIME_LIMIT=1200  # Time limit per instance
ROUND_TRIP=true
DELIVERY_WAIT_TIME=10

# Algorithm configurations
declare -A ALGORITHMS
ALGORITHMS["PP"]="false,true"
ALGORITHMS["PP_WO"]="false,false"
ALGORITHMS["DTAPP_IICR"]="true,true"
ALGORITHMS["DTAPP_IICR_WO"]="true,false"

# Experiment parameters
NFZ_COUNTS=(0 2 4)
AGENT_COUNTS=(10 50 100 200 500)
SCENARIO_COUNT=20

























































# Create directories
mkdir -p "$OUTPUT_DIR"
mkdir -p "$LOG_DIR"

# Function to run a single algorithm
run_single_algorithm() {
    local algorithm=$1
    local algorithm_results_file="$OUTPUT_DIR/${algorithm}_results.csv"
    
    echo "=== Starting $algorithm ===" >&2
    
    # Create algorithm-specific results file
    echo "Algorithm,NFZ_Count,Agent_Count,Success_Rate,Avg_Runtime,Std_Runtime,Avg_LL_Expanded,Avg_LL_Generated,Total_Instances,Solved_Instances" > "$algorithm_results_file"
    
    for nfz_count in "${NFZ_COUNTS[@]}"; do
        for agent_count in "${AGENT_COUNTS[@]}"; do
            echo "  $algorithm: Processing NFZ=$nfz_count, Agents=$agent_count" >&2
            
            local total_runtime=0
            local total_ll_expanded=0
            local total_ll_generated=0
            local solved_instances=0
            local runtimes=()
            
            for scenario_id in $(seq 0 $((SCENARIO_COUNT-1))); do
                local scenario_dir="$SCENARIOS_BASE_DIR/nfz_${nfz_count}"
                local scenario_file="$scenario_dir/urban_scenario_${nfz_count}nfz_$(printf "%03d" $scenario_id)_1000agents.3dscen"
                local map_file="$scenario_dir/urban_environment_${nfz_count}nfz.3dmap"
                
                if [[ ! -f "$scenario_file" || ! -f "$map_file" ]]; then
                    echo "    Warning: Missing files for NFZ=$nfz_count, Scenario=$scenario_id" >&2
                    continue
                fi
                
                # Run instance
                local result
                result=$(run_instance "$algorithm" "$nfz_count" "$agent_count" "$scenario_id" "$scenario_file" "$map_file")
                
                # Parse result: success,runtime,ll_expanded,ll_generated
                IFS=',' read -r success runtime ll_expanded ll_generated <<< "$result"
                
                if [[ "$success" == "1" ]]; then
                    solved_instances=$((solved_instances + 1))
                fi
                
                total_runtime=$(echo "$total_runtime + $runtime" | bc -l)
                runtimes+=("$runtime")
                
                total_ll_expanded=$(echo "$total_ll_expanded + $ll_expanded" | bc -l)
                total_ll_generated=$(echo "$total_ll_generated + $ll_generated" | bc -l)
            done
            
            # Calculate summary statistics
            local success_rate=$(echo "scale=1; $solved_instances * 100 / $SCENARIO_COUNT" | bc -l)
            local avg_runtime=$(echo "scale=1; $total_runtime / $SCENARIO_COUNT" | bc -l)
            
            # Calculate standard deviation
            local variance=0
            for runtime in "${runtimes[@]}"; do
                local diff=$(echo "$runtime - $avg_runtime" | bc -l)
                local diff_squared=$(echo "$diff * $diff" | bc -l)
                variance=$(echo "$variance + $diff_squared" | bc -l)
            done
            local std_runtime=$(echo "scale=1; sqrt($variance / $SCENARIO_COUNT)" | bc -l)
            
            local avg_ll_expanded=$(echo "scale=0; $total_ll_expanded / $SCENARIO_COUNT" | bc -l)
            local avg_ll_generated=$(echo "scale=0; $total_ll_generated / $SCENARIO_COUNT" | bc -l)
            
            # Write results
            echo "$algorithm,$nfz_count,$agent_count,$success_rate,$avg_runtime,$std_runtime,$avg_ll_expanded,$avg_ll_generated,$SCENARIO_COUNT,$solved_instances" >> "$algorithm_results_file"
            
            echo "    $algorithm: Success Rate=$success_rate%, Avg Runtime=${avg_runtime}s" >&2
        done
    done
    
    echo "=== Completed $algorithm ===" >&2
}

# Function to run a single instance (copied from run_urban_exp.sh)
run_instance() {
    local algorithm=$1
    local nfz_count=$2
    local agent_count=$3
    local scenario_id=$4
    local scenario_file=$5
    local map_file=$6
    
    local init_lns=$(echo "${ALGORITHMS[$algorithm]}" | cut -d',' -f1)
    local enable_pruning=$(echo "${ALGORITHMS[$algorithm]}" | cut -d',' -f2)
    
    local output_name="urban_${algorithm}_nfz${nfz_count}_agents${agent_count}_scenario${scenario_id}"
    local log_file="$LOG_DIR/${output_name}.log"
    
    # Run the planner
    timeout $TIME_LIMIT "$EXECUTABLE" \
        --solver "$SOLVER" \
        -m "$map_file" \
        -a "$scenario_file" \
        -k "$agent_count" \
        -t "$TIME_LIMIT" \
        -o "$output_name" \
        --roundTrip "$ROUND_TRIP" \
        --deliveryWaitTime "$DELIVERY_WAIT_TIME" \
        --initLNS "$init_lns" \
        --enablePruning "$enable_pruning" \
        > "$log_file" 2>&1
    
    local exit_code=$?
    
    # Extract results
    extract_results "$algorithm" "$log_file" "$output_name" "$exit_code" "$agent_count"
}

# Function to extract results (copied from run_urban_exp.sh)
extract_results() {
    local algorithm=$1
    local log_file=$2
    local output_name=$3
    local exit_code=$4
    local agent_count=$5
    
    local success=0
    local runtime=$TIME_LIMIT
    local planned_agents=0
    local total_agents=$agent_count
    
    if [[ $exit_code -eq 0 && -f "$log_file" ]]; then
        # Algorithm-specific parsing
        if [[ "$algorithm" == "DTAPP_IICR" || "$algorithm" == "DTAPP_IICR_WO" ]]; then
            # For DTAPP-IICR algorithms
            if grep -q "colliding pairs = 0" "$log_file"; then
                success=1
            fi
            
            # Extract runtime
            local extracted_runtime=$(grep -o "runtime = [0-9.]*" "$log_file" | tail -1 | grep -o "[0-9.]*" || echo "$TIME_LIMIT")
            runtime=${extracted_runtime:-$TIME_LIMIT}
            
        else
            # For PP algorithms
            local planning_result=$(grep -o "Planning result: [0-9]*/[0-9]*" "$log_file" | tail -1)
            if [[ -n "$planning_result" ]]; then
                planned_agents=$(echo "$planning_result" | grep -o "[0-9]*" | head -1)
                total_agents=$(echo "$planning_result" | grep -o "[0-9]*" | tail -1)
                
                planned_agents=${planned_agents:-0}
                total_agents=${total_agents:-$agent_count}
                
                if [[ "$planned_agents" -eq "$total_agents" && "$planned_agents" -gt 0 ]]; then
                    success=1
                fi
            fi
            
            # Extract runtime
            local extracted_runtime=$(grep -o "runtime = [0-9.]*" "$log_file" | tail -1 | grep -o "[0-9.]*" || echo "$TIME_LIMIT")
            runtime=${extracted_runtime:-$TIME_LIMIT}
        fi
    fi
    
    # Extract CSV metrics
    local ll_expanded=0
    local ll_generated=0
    
    local csv_file="${output_name}-LNS.csv"
    if [[ "$algorithm" == "PP" || "$algorithm" == "PP_WO" ]]; then
        csv_file="${output_name}-PP.csv"
    fi
    
    if [[ -f "$csv_file" ]]; then
        ll_expanded=$(tail -n +2 "$csv_file" | awk -F',' '{sum+=$12} END {print sum+0}')
        ll_generated=$(tail -n +2 "$csv_file" | awk -F',' '{sum+=$13} END {print sum+0}')
    fi
    
    echo "$success,$runtime,$ll_expanded,$ll_generated"
}

# Main execution
echo "Starting Parallel Urban Experiments"
echo "==================================="
echo "Time limit: ${TIME_LIMIT}s"
echo "NFZ counts: ${NFZ_COUNTS[*]}"
echo "Agent counts: ${AGENT_COUNTS[*]}"
echo "Scenarios per configuration: $SCENARIO_COUNT"
echo ""

# Start all algorithms in parallel
echo "Starting all algorithms in parallel..."

run_single_algorithm "PP" &
PP_PID=$!

run_single_algorithm "PP_WO" &
PP_WO_PID=$!

run_single_algorithm "DTAPP_IICR" &
DTAPP_PID=$!

run_single_algorithm "DTAPP_IICR_WO" &
DTAPP_WO_PID=$!

# Wait for all to complete
echo "Waiting for all algorithms to complete..."
wait $PP_PID
echo "PP completed"
wait $PP_WO_PID
echo "PP_WO completed"
wait $DTAPP_PID
echo "DTAPP_IICR completed"
wait $DTAPP_WO_PID
echo "DTAPP_IICR_WO completed"

echo ""
echo "All algorithms completed!"

# Collect results
echo "Collecting results..."
echo "Algorithm,NFZ_Count,Agent_Count,Success_Rate,Avg_Runtime,Std_Runtime,Avg_LL_Expanded,Avg_LL_Generated,Total_Instances,Solved_Instances" > "$RESULTS_FILE"

for algorithm in "PP" "PP_WO" "DTAPP_IICR" "DTAPP_IICR_WO"; do
    algorithm_results_file="$OUTPUT_DIR/${algorithm}_results.csv"
    if [[ -f "$algorithm_results_file" ]]; then
        tail -n +2 "$algorithm_results_file" >> "$RESULTS_FILE"
        echo "Added $algorithm results"
    fi
done

echo ""
echo "Parallel Urban Experiments completed successfully!"
echo "Results saved in: $RESULTS_FILE"
echo ""
echo "You can now run: python plot_urban_results.py"
