#!/bin/bash

# Experiment 1: Scalability Evaluation
# Tests different obstacle densities and agent counts across multiple scenarios
# Collects success rates, runtime, and cost metrics

echo "=== Starting Experiment 1: Scalability Evaluation ==="
echo "Timestamp: $(date)"
echo ""

# Configuration
OBSTACLE_DENSITIES=("0pct" "5pct" "10pct" "25pct" "50pct")
AGENT_COUNTS=(100 200 300 400 500 600 700 800 900 1000)
SCENARIOS=(0 1 2 3 4 5 6 7 8 9)
TIME_LIMIT=300  # 5 minutes per run
OUTPUT_DIR="run_experiments/results"
RESULTS_FILE="${OUTPUT_DIR}/experiment1_results.csv"
SUMMARY_FILE="${OUTPUT_DIR}/experiment1_summary.csv"

# Create output directory
mkdir -p "${OUTPUT_DIR}"

# Initialize results file with header
echo "Obstacle_Density,Agent_Count,Scenario,Success_Rate,Successful_Agents,Total_Agents,Runtime,Initial_Cost,Timestamp" > "${RESULTS_FILE}"

echo "Results will be saved to: ${RESULTS_FILE}"
echo "Summary will be saved to: ${SUMMARY_FILE}"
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

# Main experiment loop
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

echo "Total planned runs: ${total_runs}"
echo ""

# Run experiments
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
                --screen=0 2>&1)
            end_time=$(date +%s.%N)
            
            # Extract metrics
            metrics=$(extract_metrics "$output")
            timestamp=$(date)
            
            # Save results
            echo "${density},${agents},${scenario},${metrics},${timestamp}" >> "${RESULTS_FILE}"
            
            # Clean up temporary files
            rm -f "${output_prefix}"* 2>/dev/null
            
            echo "DONE"
        done
        
        echo "  Completed ${agents} agents for ${density} obstacles"
    done
    
    echo "Completed all tests for ${density} obstacles"
    echo ""
done

echo "=== Generating Summary Statistics ==="

# Generate summary file with mean, std dev, min, max for each configuration
echo "Obstacle_Density,Agent_Count,Mean_Success_Rate,Std_Success_Rate,Min_Success_Rate,Max_Success_Rate,Mean_Runtime,Std_Runtime,Sample_Size" > "${SUMMARY_FILE}"

for density in "${OBSTACLE_DENSITIES[@]}"; do
    for agents in "${AGENT_COUNTS[@]}"; do
        # Extract success rates for this configuration
        success_rates=$(grep "^${density},${agents}," "${RESULTS_FILE}" | cut -d',' -f4 | grep -v "Success_Rate")
        runtimes=$(grep "^${density},${agents}," "${RESULTS_FILE}" | cut -d',' -f7 | grep -v "Runtime")
        
        if [[ -n "$success_rates" ]]; then
            # Calculate statistics using awk
            stats=$(echo "$success_rates" | awk '
            {
                sum += $1
                sumsq += $1*$1
                if (NR == 1) {min = max = $1}
                if ($1 < min) min = $1
                if ($1 > max) max = $1
                values[NR] = $1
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
                    printf "%.2f,%.2f,%.2f,%.2f", mean, std, min, max
                } else {
                    print "0,0,0,0"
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
            
            sample_size=$(echo "$success_rates" | wc -l)
            echo "${density},${agents},${stats},${runtime_stats},${sample_size}" >> "${SUMMARY_FILE}"
        fi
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
echo "Top 5 configurations by mean success rate:"
tail -n +2 "${SUMMARY_FILE}" | sort -t',' -k3 -nr | head -5 | while IFS=',' read -r density agents mean_sr std_sr min_sr max_sr mean_rt std_rt samples; do
    echo "  ${density} obstacles, ${agents} agents: ${mean_sr}% ± ${std_sr}% (${samples} runs)"
done

echo ""
echo "Bottom 5 configurations by mean success rate:"
tail -n +2 "${SUMMARY_FILE}" | sort -t',' -k3 -n | head -5 | while IFS=',' read -r density agents mean_sr std_sr min_sr max_sr mean_rt std_rt samples; do
    echo "  ${density} obstacles, ${agents} agents: ${mean_sr}% ± ${std_sr}% (${samples} runs)"
done

echo ""
echo "Experiment 1 completed successfully!" 