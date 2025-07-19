#!/bin/bash

# Experiment 1: Scalability Evaluation with Algorithm Configurations
# Tests different obstacle densities, agent counts, and algorithm configurations
# Collects success rates, runtime, and cost metrics

echo "=== Starting Experiment 1: Scalability Evaluation with Algorithm Configurations ==="
echo "Timestamp: $(date)"
echo ""

# Configuration
OBSTACLE_DENSITIES=("5pct" "10pct" "25pct" "50pct")
AGENT_COUNTS=(10 50 100 200 500 700 1000)
SCENARIOS=(0 1 2 3 4 5 6 7 8 9)
TIME_LIMIT=1800  # 30 minutes per run
SEED=42
DELIVERY_WAIT_TIME=10
ROUND_TRIP=True
OUTPUT_DIR="run_experiments/results"
RESULTS_FILE="${OUTPUT_DIR}/experiment1_results.csv"
SUMMARY_FILE="${OUTPUT_DIR}/experiment1_summary.csv"

# Create output directory
mkdir -p "${OUTPUT_DIR}"

# Algorithm configurations to test
declare -A CONFIGS
CONFIGS["PP_NoPruning"]="initLNS=false enablePruning=false"
CONFIGS["PP_WithPruning"]="initLNS=false enablePruning=true"
CONFIGS["LNS_NoPruning"]="initLNS=true enablePruning=false"
CONFIGS["LNS_WithPruning"]="initLNS=true enablePruning=true"

# Initialize results file with header
echo "Obstacle_Density,Agent_Count,Scenario,Configuration,InitLNS,EnablePruning,Success_Rate,Successful_Agents,Total_Agents,Runtime,Initial_Cost,Solution_Cost,Preprocessing_Time,Timestamp" > "${RESULTS_FILE}"

echo "Results will be saved to: ${RESULTS_FILE}"
echo "Summary will be saved to: ${SUMMARY_FILE}"
echo ""
echo "Testing ${#OBSTACLE_DENSITIES[@]} obstacle densities × ${#AGENT_COUNTS[@]} agent counts × ${#SCENARIOS[@]} scenarios × ${#CONFIGS[@]} configurations"
echo ""

# Function to extract metrics from CSV files
extract_metrics_from_csv() {
    local output_prefix="$1"
    local agents_param="$2"
    local init_lns_flag="$3"
    
    # Determine which CSV file to read based on initLNS setting
    local csv_file=""
    if [[ "$init_lns_flag" == "true" ]]; then
        csv_file="${output_prefix}-LNS.csv"
    else
        csv_file="${output_prefix}-PP.csv"
    fi
    
    # Check if CSV file exists
    if [[ ! -f "$csv_file" ]]; then
        echo "0,0,$agents_param,0,0,0,0"
        return
    fi
    
    # Read the CSV file (skip header, get the data line)
    local csv_line=$(tail -n 1 "$csv_file")
    
    # Parse CSV fields (comma-separated)
    IFS=',' read -ra FIELDS <<< "$csv_line"
    
    # Extract relevant fields based on CSV structure
    local num_agents="${FIELDS[0]}"
    local runtime="${FIELDS[1]}"
    local solution_cost="${FIELDS[2]}"
    local initial_cost="${FIELDS[3]}"
    local preprocessing_time="${FIELDS[4]}"  # preprocessing time is at index 4
    local success="${FIELDS[18]}"  # success column is at index 18
    
    # Calculate success rate and successful agents
    local success_rate="0"
    local successful_agents="0"
    if [[ -n "$success" && "$success" != "0" ]]; then
        # Convert decimal success rate to percentage and successful agents
        success_rate=$(echo "$success * 100" | bc -l | xargs printf "%.1f")
        successful_agents=$(echo "$success * $agents_param" | bc -l | xargs printf "%.0f")
    fi
    
    echo "${success_rate},${successful_agents},${agents_param},${runtime},${initial_cost},${solution_cost},${preprocessing_time}"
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
                    config_params="${CONFIGS[$config_name]}"
                    init_lns=$(echo "$config_params" | grep -o 'initLNS=[^ ]*' | cut -d'=' -f2)
                    enable_pruning=$(echo "$config_params" | grep -o 'enablePruning=[^ ]*' | cut -d'=' -f2)
                    echo "${density},${agents},${scenario},${config_name},${init_lns},${enable_pruning},0,0,0,0,0,0,0,$(date)" >> "${RESULTS_FILE}"
                done
                continue
            fi
            
            for config_name in "${!CONFIGS[@]}"; do
                ((completed_runs++))
                
                # Progress indicator
                progress=$((completed_runs * 100 / total_runs))
                echo -n "      Config ${config_name} [${completed_runs}/${total_runs}, ${progress}%]... "
                
                # Parse configuration parameters
                config_params="${CONFIGS[$config_name]}"
                init_lns=$(echo "$config_params" | grep -o 'initLNS=[^ ]*' | cut -d'=' -f2)
                enable_pruning=$(echo "$config_params" | grep -o 'enablePruning=[^ ]*' | cut -d'=' -f2)
                
                # Set up output prefix
                output_prefix="${OUTPUT_DIR}/temp_${density}_${agents}_${scenario}_${config_name}"
                
                # Build command based on configuration
                cmd="./preflight_plan"
                cmd+=" -m \"$map_file\""
                cmd+=" -a \"$scenario_file\""
                cmd+=" -o \"$output_prefix\""
                cmd+=" -k $agents"
                cmd+=" -t $TIME_LIMIT"
                cmd+=" --outputPaths=\"${output_prefix}_paths.txt\""
                cmd+=" --seed=$SEED"
                cmd+=" --deliveryWaitTime=$DELIVERY_WAIT_TIME"
                cmd+=" --roundTrip=$ROUND_TRIP"
                cmd+=" --initLNS=$init_lns"
                cmd+=" --screen=1"
                
                # Add enablePruning only if it's true (assuming false is default)
                if [[ "$enable_pruning" == "true" ]]; then
                    cmd+=" --enablePruning=true"
                fi
                
                # Run the planner
                start_time=$(date +%s.%N)
                output=$(eval "$cmd" 2>&1)
                end_time=$(date +%s.%N)
                
                # Calculate actual runtime
                actual_runtime=$(echo "$end_time - $start_time" | bc)
                
                # Extract metrics from CSV file
                metrics=$(extract_metrics_from_csv "$output_prefix" "$agents" "$init_lns")
                timestamp=$(date)
                
                # Save results
                echo "${density},${agents},${scenario},${config_name},${init_lns},${enable_pruning},${metrics},${timestamp}" >> "${RESULTS_FILE}"
                
                # Clean up temporary files
                rm -f "${output_prefix}"* 2>/dev/null
                
                echo "DONE"
            done
        done
        
        echo "  Completed ${agents} agents for ${density} obstacles"
    done
    
    echo "Completed all tests for ${density} obstacles"
    echo ""
done

echo "=== Generating Summary Statistics ==="

# Generate summary file with statistics for each configuration
echo "Obstacle_Density,Agent_Count,Configuration,InitLNS,EnablePruning,Mean_Success_Rate,Std_Success_Rate,Min_Success_Rate,Max_Success_Rate,Mean_Runtime,Std_Runtime,Mean_Preprocessing_Time,Std_Preprocessing_Time,Sample_Size,Successful_Scenarios" > "${SUMMARY_FILE}"

for density in "${OBSTACLE_DENSITIES[@]}"; do
    for agents in "${AGENT_COUNTS[@]}"; do
        for config_name in "${!CONFIGS[@]}"; do
            config_params="${CONFIGS[$config_name]}"
            init_lns=$(echo "$config_params" | grep -o 'initLNS=[^ ]*' | cut -d'=' -f2)
            enable_pruning=$(echo "$config_params" | grep -o 'enablePruning=[^ ]*' | cut -d'=' -f2)
            
            # Extract success rates, runtimes, and preprocessing times for this configuration
            success_rates=$(grep "^${density},${agents},[^,]*,${config_name}," "${RESULTS_FILE}" | cut -d',' -f7 | grep -v "Success_Rate")
            runtimes=$(grep "^${density},${agents},[^,]*,${config_name}," "${RESULTS_FILE}" | cut -d',' -f10 | grep -v "Runtime")
            preprocessing_times=$(grep "^${density},${agents},[^,]*,${config_name}," "${RESULTS_FILE}" | cut -d',' -f13 | grep -v "Preprocessing_Time")
            
            if [[ -n "$success_rates" ]]; then
                # Calculate statistics using awk
                stats=$(echo "$success_rates" | awk '
                {
                    sum += $1
                    sumsq += $1*$1
                    if (NR == 1) {min = max = $1}
                    if ($1 < min) min = $1
                    if ($1 > max) max = $1
                    if ($1 > 0) successful++
                }
                END {
                    if (NR > 0) {
                        mean = sum/NR
                        if (NR > 1) {
                            variance = (sumsq - sum*sum/NR)/(NR-1)
                            std = sqrt(variance)
                        } else {
                            std = 0
                        }
                        printf "%.2f,%.2f,%.2f,%.2f,%d", mean, std, min, max, successful
                    } else {
                        print "0,0,0,0,0"
                    }
                }')
                
                runtime_stats=$(echo "$runtimes" | awk '
                {
                    sum += $1
                    sumsq += $1*$1
                }
                END {
                    if (NR > 0) {
                        mean = sum/NR
                        if (NR > 1) {
                            variance = (sumsq - sum*sum/NR)/(NR-1)
                            std = sqrt(variance)
                        } else {
                            std = 0
                        }
                        printf "%.2f,%.2f", mean, std
                    } else {
                        print "0,0"
                    }
                }')
                
                preprocessing_stats=$(echo "$preprocessing_times" | awk '
                {
                    sum += $1
                    sumsq += $1*$1
                }
                END {
                    if (NR > 0) {
                        mean = sum/NR
                        if (NR > 1) {
                            variance = (sumsq - sum*sum/NR)/(NR-1)
                            std = sqrt(variance)
                        } else {
                            std = 0
                        }
                        printf "%.2f,%.2f", mean, std
                    } else {
                        print "0,0"
                    }
                }')
                
                sample_size=$(echo "$success_rates" | wc -l)
                echo "${density},${agents},${config_name},${init_lns},${enable_pruning},${stats},${runtime_stats},${preprocessing_stats},${sample_size}" >> "${SUMMARY_FILE}"
            fi
        done
    done
done

echo "=== Experiment 1 Complete ==="
echo "Total runs completed: ${completed_runs}"
echo "Results saved to: ${RESULTS_FILE}"
echo "Summary saved to: ${SUMMARY_FILE}"
echo "End timestamp: $(date)"

# Display quick summary
echo ""
echo "=== Quick Summary ==="
echo "Best configurations by success rate (top 10):"
tail -n +2 "${SUMMARY_FILE}" | sort -t',' -k6 -nr | head -10 | while IFS=',' read -r density agents config init_lns enable_pruning mean_sr std_sr min_sr max_sr mean_rt std_rt mean_prep std_prep samples successful; do
    echo "  ${density}, ${agents} agents, ${config}: ${mean_sr}% ± ${std_sr}% (${successful}/${samples} scenarios)"
done

echo ""
echo "Fastest configurations by runtime (top 10):"
tail -n +2 "${SUMMARY_FILE}" | sort -t',' -k10 -n | head -10 | while IFS=',' read -r density agents config init_lns enable_pruning mean_sr std_sr min_sr max_sr mean_rt std_rt mean_prep std_prep samples successful; do
    echo "  ${density}, ${agents} agents, ${config}: ${mean_rt}s ± ${std_rt}s runtime"
done

echo ""
echo "Experiment 1 completed successfully!" 