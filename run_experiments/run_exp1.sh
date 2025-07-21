#!/bin/bash

# Enhanced Experiment 1: Algorithm Comparison (PP, LNS, UAV-CBS, UAV-ECBS)
# Tests all algorithms WITH PRUNING ENABLED for fair comparison
# Collects success rate, runtime, and cost metrics

echo "=== Enhanced Experiment 1: Algorithm Comparison ==="
echo "Testing: PP_withPruning, LNS_withPruning, UAV-CBS_withPruning, UAV-ECBS_withPruning"
echo "Timestamp: $(date)"
echo ""

# Configuration
OBSTACLE_DENSITIES=("5pct" "10pct" "25pct")
AGENT_COUNTS=(10 20 50 100)  # Smaller counts for CBS/ECBS
SCENARIOS=(0 1 2 3 4)  # Reduced scenarios for faster testing
TIME_LIMIT=300  # 5 minutes per run
SEED=0
DELIVERY_WAIT_TIME=10  # 5 minutes delivery wait
ROUND_TRIP=true
OUTPUT_DIR="run_experiments/results"
RESULTS_FILE="${OUTPUT_DIR}/enhanced_experiment1_results.csv"
SUMMARY_FILE="${OUTPUT_DIR}/enhanced_experiment1_summary.csv"

# Create output directory
mkdir -p "${OUTPUT_DIR}"

# Algorithm configurations to test (ALL WITH PRUNING ENABLED)
declare -A CONFIGS
CONFIGS["PP_WithPruning"]="solver=LNS initLNS=false enablePruning=true"
CONFIGS["LNS_WithPruning"]="solver=LNS initLNS=true enablePruning=true"
CONFIGS["UAV_CBS"]="solver=UAV-CBS enablePruning=true"
CONFIGS["UAV_ECBS"]="solver=UAV-ECBS suboptimalityBound=1.3 focalSearch=true enablePruning=true"

# Initialize results file with header
echo "Obstacle_Density,Agent_Count,Scenario,Algorithm,Success,Runtime,Cost,Nodes_Expanded,Solution_Quality,Instance_Success_Rate,Timestamp" > "${RESULTS_FILE}"

echo "Results will be saved to: ${RESULTS_FILE}"
echo "Summary will be saved to: ${SUMMARY_FILE}"
echo ""
echo "Testing ${#OBSTACLE_DENSITIES[@]} obstacle densities × ${#AGENT_COUNTS[@]} agent counts × ${#SCENARIOS[@]} scenarios × ${#CONFIGS[@]} algorithms"
echo ""
echo "NOTE: Instance_Success_Rate = 100% if algorithm solves the instance, 0% if it fails (for fair algorithm comparison)"
echo ""

# Function to extract metrics from output
extract_metrics_from_output() {
    local output_text="$1"
    local algorithm="$2"
    local agents="$3"
    local runtime_limit="$4"
    
    # Initialize default values
    local success="false"
    local runtime="$runtime_limit"
    local cost="0"
    local nodes_expanded="0"
    local solution_quality="failed"
    
    # Check if solution was found
    if echo "$output_text" | grep -q "found solution\|Solution found\|Initial solution cost\|solution cost ="; then
        success="true"
        solution_quality="success"
        
        # Extract runtime
        if echo "$output_text" | grep -q "Runtime:"; then
            runtime=$(echo "$output_text" | grep "Runtime:" | tail -1 | sed 's/.*Runtime: *\([0-9.]*\).*/\1/')
        elif echo "$output_text" | grep -q "runtime ="; then
            runtime=$(echo "$output_text" | grep "runtime =" | tail -1 | sed 's/.*runtime = *\([0-9.]*\).*/\1/')
        fi
        
        # Extract cost based on algorithm
        if [[ "$algorithm" == "UAV_CBS" ]] || [[ "$algorithm" == "UAV_ECBS" ]]; then
            # For CBS/ECBS: look for "Total cost:"
            if echo "$output_text" | grep -q "Total cost:"; then
                cost=$(echo "$output_text" | grep "Total cost:" | tail -1 | sed 's/.*Total cost: *\([0-9.]*\).*/\1/')
            fi
            
            # Extract nodes expanded
            if echo "$output_text" | grep -q "Nodes expanded:"; then
                nodes_expanded=$(echo "$output_text" | grep "Nodes expanded:" | tail -1 | sed 's/.*Nodes expanded: *\([0-9]*\).*/\1/')
            fi
        else
            # For LNS/PP: prioritize final summary line over iteration lines
            if echo "$output_text" | grep -q "Initial solution cost ="; then
                cost=$(echo "$output_text" | grep "Initial solution cost =" | tail -1 | sed 's/.*Initial solution cost = *\([0-9.]*\).*/\1/')
            elif echo "$output_text" | grep -q "final solution cost ="; then
                cost=$(echo "$output_text" | grep "final solution cost =" | tail -1 | sed 's/.*final solution cost = *\([0-9.]*\).*/\1/')
            elif echo "$output_text" | grep -q "solution cost ="; then
                # Get the last iteration line (not the summary line)
                cost=$(echo "$output_text" | grep "solution cost =" | grep "Iteration" | tail -1 | sed 's/.*solution cost = *\([0-9.]*\).*/\1/')
                # If no iteration line found, get any solution cost line
                if [[ "$cost" == "" ]]; then
                    cost=$(echo "$output_text" | grep "solution cost =" | tail -1 | sed 's/.*solution cost = *\([0-9.]*\).*/\1/')
                fi
            fi
        fi
    else
        # Check if it was a timeout
        if echo "$output_text" | grep -q "Time limit exceeded\|Timeout"; then
            solution_quality="timeout"
            runtime="$runtime_limit"
        else
            solution_quality="failed"
        fi
    fi
    
    # Clean up numeric values
    runtime=$(echo "$runtime" | sed 's/s$//' | head -c 10)  # Remove 's' suffix and limit length
    cost=$(echo "$cost" | sed 's/,.*$//' | head -c 10)      # Remove everything after comma and limit length
    
    # Ensure we have numeric values
    [[ ! "$runtime" =~ ^[0-9.]+$ ]] && runtime="$runtime_limit"
    [[ ! "$cost" =~ ^[0-9.]+$ ]] && cost="0"
    [[ ! "$nodes_expanded" =~ ^[0-9]+$ ]] && nodes_expanded="0"
    
    echo "${success},${runtime},${cost},${nodes_expanded},${solution_quality}"
}

# Main experiment loop
total_runs=0
completed_runs=0

# Calculate total number of runs
for density in "${OBSTACLE_DENSITIES[@]}"; do
    for agents in "${AGENT_COUNTS[@]}"; do
        for scenario in "${SCENARIOS[@]}"; do
            for config in "${!CONFIGS[@]}"; do
                ((total_runs++))
            done
        done
    done
done

echo "Total planned runs: ${total_runs}"
echo ""

# Run experiments
for density in "${OBSTACLE_DENSITIES[@]}"; do
    echo "=== Testing Obstacle Density: ${density} ==="
    
    for agents in "${AGENT_COUNTS[@]}"; do
        echo "  Testing ${agents} agents..."
        
        for scenario in "${SCENARIOS[@]}"; do
            echo "    Scenario ${scenario}..."
            
            # Check if files exist first
            map_file="experiment1/obstacles_${density}/environment.3dmap"
            scenario_file="experiment1/obstacles_${density}/scenario_${scenario}.3dscen"
            
            if [[ ! -f "$map_file" ]] || [[ ! -f "$scenario_file" ]]; then
                echo "      SKIP (files not found: $map_file or $scenario_file)"
                # Add skipped entries for all configurations
                for config_name in "${!CONFIGS[@]}"; do
                    ((completed_runs++))
                    echo "${density},${agents},${scenario},${config_name},false,0,0,0,file_missing,0.0,$(date)" >> "${RESULTS_FILE}"
                done
                continue
            fi
            
            for config_name in "${!CONFIGS[@]}"; do
                ((completed_runs++))
                
                # Progress indicator
                progress=$((completed_runs * 100 / total_runs))
                echo -n "      ${config_name} [${completed_runs}/${total_runs}, ${progress}%]... "
                
                # Parse configuration parameters
                config_params="${CONFIGS[$config_name]}"
                
                # Set up output prefix
                output_prefix="${OUTPUT_DIR}/temp_${density}_${agents}_${scenario}_${config_name}"
                
                # Build command
                cmd="./preflight_plan"
                cmd+=" -m \"$map_file\""
                cmd+=" -a \"$scenario_file\""
                cmd+=" -k $agents"
                cmd+=" -t $TIME_LIMIT"
                cmd+=" -o \"$output_prefix\""
                cmd+=" --seed $SEED"
                cmd+=" --roundTrip $ROUND_TRIP"
                cmd+=" --deliveryWaitTime $DELIVERY_WAIT_TIME"
                cmd+=" --screen 0"  # Minimal output
                
                # Add algorithm-specific parameters
                for param in $config_params; do
                    key=$(echo "$param" | cut -d'=' -f1)
                    value=$(echo "$param" | cut -d'=' -f2)
                    cmd+=" --$key $value"
                done
                
                # Run the command and capture output
                start_time=$(date +%s.%N)
                output=$(eval "$cmd" 2>&1)
                end_time=$(date +%s.%N)
                actual_runtime=$(echo "$end_time - $start_time" | bc -l)
                
                # Initialize defaults
                success="false"
                runtime="$TIME_LIMIT"
                cost="0"
                nodes_expanded="0"
                solution_quality="failed"
                instance_success_rate="0.0"
                
                # Check if CSV file was generated and extract metrics
                csv_files=$(ls "${output_prefix}"*.csv 2>/dev/null || echo "")
                
                if [[ -n "$csv_files" ]]; then
                    # Find the correct CSV file based on algorithm
                    result_csv=""
                    if [[ "$config_name" == *"LNS"* ]]; then
                        if [[ -f "${output_prefix}-LNS.csv" ]]; then
                            result_csv="${output_prefix}-LNS.csv"
                        elif [[ -f "${output_prefix}-initLNS.csv" ]]; then
                            result_csv="${output_prefix}-initLNS.csv"
                        fi
                    elif [[ "$config_name" == *"PP"* ]]; then
                        if [[ -f "${output_prefix}-PP.csv" ]]; then
                            result_csv="${output_prefix}-PP.csv"
                        fi
                    elif [[ "$config_name" == *"UAV_CBS"* ]]; then
                        if [[ -f "${output_prefix}-UAV-CBS-results.csv" ]]; then
                            result_csv="${output_prefix}-UAV-CBS-results.csv"
                        elif [[ -f "${output_prefix}-UAV-CBS.csv" ]]; then
                            result_csv="${output_prefix}-UAV-CBS.csv"
                        fi
                    elif [[ "$config_name" == *"UAV_ECBS"* ]]; then
                        if [[ -f "${output_prefix}-UAV-ECBS-results.csv" ]]; then
                            result_csv="${output_prefix}-UAV-ECBS-results.csv"
                        elif [[ -f "${output_prefix}-UAV-ECBS.csv" ]]; then
                            result_csv="${output_prefix}-UAV-ECBS.csv"
                        fi
                    fi
                    
                    # Extract metrics from CSV file if found (PRIORITY: CSV over text parsing)
                    if [[ -n "$result_csv" && -f "$result_csv" ]]; then
                        csv_data=$(tail -n 1 "$result_csv")
                        
                        # Extract success flag from CSV (column 19)
                        csv_success_rate=$(echo "$csv_data" | cut -d',' -f19)
                        if [[ "$csv_success_rate" == "1" ]] || [[ "$csv_success_rate" == "1.0" ]]; then
                            success="true"
                            solution_quality="success"
                            instance_success_rate="100.0"
                        else
                            success="false"
                            solution_quality="failed"
                            instance_success_rate="0.0"
                        fi
                        
                        # Extract cost (column 3) and runtime (column 2) from CSV
                        cost=$(echo "$csv_data" | cut -d',' -f3)
                        runtime=$(echo "$csv_data" | cut -d',' -f2)
                        
                        # Extract nodes expanded for CBS/ECBS (column 13)
                        if [[ "$config_name" == *"UAV_CBS"* ]] || [[ "$config_name" == *"UAV_ECBS"* ]]; then
                            nodes_expanded=$(echo "$csv_data" | cut -d',' -f13)
                        fi
                        
                        # Check if runtime indicates timeout
                        if (( $(echo "$runtime >= $TIME_LIMIT" | bc -l) )); then
                            success="false"
                            solution_quality="timeout"
                            instance_success_rate="0.0"
                        fi
                    fi
                else
                    # Fallback to text parsing if no CSV file found
                    metrics=$(extract_metrics_from_output "$output" "$config_name" "$agents" "$TIME_LIMIT")
                    IFS=',' read -ra METRIC_FIELDS <<< "$metrics"
                    
                    success="${METRIC_FIELDS[0]}"
                    runtime="${METRIC_FIELDS[1]}"
                    cost="${METRIC_FIELDS[2]}"
                    nodes_expanded="${METRIC_FIELDS[3]}"
                    solution_quality="${METRIC_FIELDS[4]}"
                    
                    # Instance-level success rate: 100% if solved, 0% if failed
                    if [[ "$success" == "true" ]]; then
                        instance_success_rate="100.0"
                    else
                        instance_success_rate="0.0"
                    fi
                fi
                
                # Use actual runtime if extraction failed
                if [[ "$runtime" == "$TIME_LIMIT" ]] && [[ "$solution_quality" == "success" ]]; then
                    runtime=$(printf "%.3f" "$actual_runtime")
                fi
                
                # Write results to CSV
                echo "${density},${agents},${scenario},${config_name},${success},${runtime},${cost},${nodes_expanded},${solution_quality},${instance_success_rate},$(date)" >> "${RESULTS_FILE}"
                
                # Clean up temporary files
                rm -f "${output_prefix}"*.csv 2>/dev/null
                
                # Status update
                if [[ "$success" == "true" ]]; then
                    echo "✓ (${runtime}s, cost=${cost})"
                else
                    echo "✗ (${solution_quality})"
                fi
                
                # Small delay to prevent system overload
                sleep 1
            done
        done
    done
done

echo ""
echo "=== Experiment Complete! ==="
echo "Results saved to: ${RESULTS_FILE}"
echo ""

# Generate summary statistics
echo "Generating summary statistics..."

# Create summary file
echo "Algorithm,Total_Runs,Successful_Runs,Instance_Success_Rate,Avg_Runtime,Avg_Cost,Avg_Nodes_Expanded" > "${SUMMARY_FILE}"

# Calculate summary for each algorithm
for config_name in "${!CONFIGS[@]}"; do
    # Extract data for this algorithm
    algorithm_data=$(grep ",$config_name," "${RESULTS_FILE}" | grep -v "Algorithm")
    
    if [[ -z "$algorithm_data" ]]; then
        echo "${config_name},0,0,0.0,0.0,0.0,0" >> "${SUMMARY_FILE}"
        continue
    fi
    
    total_runs=$(echo "$algorithm_data" | wc -l)
    successful_runs=$(echo "$algorithm_data" | grep ",true," | wc -l)
    success_rate=$(echo "scale=1; $successful_runs * 100 / $total_runs" | bc -l)
    
    # Calculate averages for successful runs only
    successful_data=$(echo "$algorithm_data" | grep ",true,")
    
    if [[ -n "$successful_data" ]]; then
        avg_runtime=$(echo "$successful_data" | cut -d',' -f6 | awk '{sum+=$1} END {if(NR>0) print sum/NR; else print 0}')
        avg_cost=$(echo "$successful_data" | cut -d',' -f7 | awk '{sum+=$1} END {if(NR>0) print sum/NR; else print 0}')
        avg_nodes=$(echo "$successful_data" | cut -d',' -f8 | awk '{sum+=$1} END {if(NR>0) print sum/NR; else print 0}')
    else
        avg_runtime="0.0"
        avg_cost="0.0"
        avg_nodes="0"
    fi
    
    echo "${config_name},${total_runs},${successful_runs},${success_rate},${avg_runtime},${avg_cost},${avg_nodes}" >> "${SUMMARY_FILE}"
done

echo "Summary saved to: ${SUMMARY_FILE}"
echo ""
echo "=== Summary Statistics ==="
cat "${SUMMARY_FILE}"
echo ""
echo "Experiment completed successfully!" 