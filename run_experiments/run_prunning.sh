#!/bin/bash

# Experiment 2: Testing Impact of Pruning on PP
# Compare PP with and without pruning on 5% obstacle maps
# Test with 5, 25, and 50 agents using existing scenarios

# Configuration
TIMEOUT=300   # 5 minute timeout for testing
SCENARIOS_DIR="experiment1/obstacles_5pct"
MAP_FILE="$SCENARIOS_DIR/environment.3dmap"
OUTPUT_DIR="pruning_results"
RESULTS_FILE="pruning_comparison_results.csv"

# Agent counts to test (reduced for better success rates)
AGENT_COUNTS=(10 50 100)

# Algorithm variants to test (with and without pruning) - testing just PP for now
ALGORITHM_VARIANTS=(PP_NO_PRUNING LNS_NO_PRUNING PP_WITH_PRUNING LNS_WITH_PRUNING)

# Create output directory
mkdir -p "$OUTPUT_DIR"

# Initialize results file with updated headers
echo "Algorithm,Agents,Success_Rate,Runtime,Avg_Planned_Agents" > "$OUTPUT_DIR/$RESULTS_FILE"

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
BLUE='\033[0;34m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

echo -e "${BLUE}=== Experiment 1: Pruning Impact on PP ===${NC}"
echo -e "${BLUE}Testing agent counts: ${AGENT_COUNTS[*]}${NC}"
echo -e "${BLUE}Map: $MAP_FILE${NC}"
echo -e "${BLUE}Timeout: ${TIMEOUT}s${NC}"
echo ""

# Available scenario files
SCENARIO_FILES=(
    "../experiment1/obstacles_5pct/scenario_0.3dscen"
    "../experiment1/obstacles_5pct/scenario_1.3dscen"
    "../experiment1/obstacles_5pct/scenario_2.3dscen"
    "../experiment1/obstacles_5pct/scenario_3.3dscen"
    "../experiment1/obstacles_5pct/scenario_4.3dscen"
    "../experiment1/obstacles_5pct/scenario_5.3dscen"
    "../experiment1/obstacles_5pct/scenario_6.3dscen"
    "../experiment1/obstacles_5pct/scenario_7.3dscen"
    "../experiment1/obstacles_5pct/scenario_8.3dscen"
    "../experiment1/obstacles_5pct/scenario_9.3dscen"
    "../experiment1/obstacles_5pct/scenario_10.3dscen"
    "../experiment1/obstacles_5pct/scenario_11.3dscen"
    "../experiment1/obstacles_5pct/scenario_12.3dscen"
    "../experiment1/obstacles_5pct/scenario_13.3dscen"
    "../experiment1/obstacles_5pct/scenario_14.3dscen"
    "../experiment1/obstacles_5pct/scenario_15.3dscen"
    "../experiment1/obstacles_5pct/scenario_16.3dscen"
    "../experiment1/obstacles_5pct/scenario_17.3dscen"
    "../experiment1/obstacles_5pct/scenario_18.3dscen"
    "../experiment1/obstacles_5pct/scenario_19.3dscen"

)

# Function to run a single test
run_test() {
    local algo_variant=$1
    local agent_count=$2
    local scenario_file=$3
    local output_prefix=$4
    local use_pruning=$5
    
    local cmd="../preflight_plan -m ../$MAP_FILE -a $scenario_file -k $agent_count -t $TIMEOUT -o $output_prefix --outputPaths=paths.txt --seed=0 --deliveryWaitTime=10 --roundTrip=false"
    
    # Add algorithm-specific parameters
    if [[ $algo_variant == PP_* ]]; then
        cmd="$cmd --initLNS false"
    elif [[ $algo_variant == LNS_* ]]; then
        cmd="$cmd --initLNS true"
    fi
    
    # Add pruning parameter
    if [[ $use_pruning == true ]]; then
        cmd="$cmd --enablePruning true"
    else
        cmd="$cmd --enablePruning false"
    fi
    
    # Debug: print the command
    echo "DEBUG: Running $cmd" >> "${output_prefix}.debug"
    
    # Run the command with eval for safe execution
    eval "timeout ${TIMEOUT}s $cmd > \"${output_prefix}.log\" 2>&1"
    local exit_code=$?
    
    # Parse results
    local success=0
    local runtime=$TIMEOUT  # Default to timeout value
    
    # Extract planned agents and determine success based on ALL agents planned
    local planned_agents=0
    local total_agents=$agent_count
    
    if [ $exit_code -eq 0 ]; then
        # Extract planned agents if process completed
        if grep -q "Planning result\|solution cost" "${output_prefix}.log"; then
            # For PP: extract from "Planning result: X/Y agents planned successfully"
            if grep -q "Planning result:" "${output_prefix}.log"; then
                planned_agents=$(grep "Planning result:" "${output_prefix}.log" | grep -o "[0-9]*/" | grep -o "[0-9]*" || echo "0")
            # For LNS: check if final iteration has 0 colliding pairs (means all agents planned)
            elif grep -q "colliding pairs = 0" "${output_prefix}.log"; then
                planned_agents=$total_agents  # All agents planned successfully
            fi
            
            # Success only if ALL agents were planned
            if [ "$planned_agents" -eq "$total_agents" ]; then
                success=1
                # Only use actual runtime for successful instances
                runtime=$(grep -o "runtime = [0-9.]*" "${output_prefix}.log" | tail -1 | grep -o "[0-9.]*" || echo "$TIMEOUT")
            fi
        fi
    fi
    
    echo "$success,$runtime,$planned_agents"
}

# Main experiment loop
for agent_count in "${AGENT_COUNTS[@]}"; do
    echo -e "${YELLOW}=== Testing with $agent_count agents ===${NC}"
    
    # Test each algorithm variant
    for algo_variant in "${ALGORITHM_VARIANTS[@]}"; do
        
        echo -e "${BLUE}Testing $algo_variant...${NC}"
        
        # Determine if pruning should be enabled
        use_pruning=false
        if [[ $algo_variant == *"WITH_PRUNING"* ]]; then
            use_pruning=true
        fi
        
        # Arrays to store results for 20 instances
        declare -a successes
        declare -a runtimes
        declare -a planned_agents_list
        
        # Use all available scenario files
        num_instances=${#SCENARIO_FILES[@]}
        timeout_count=0
        
        for ((instance=1; instance<=num_instances; instance++)); do
            echo -e "  Instance $instance/$num_instances..."
            
            # Cycle through scenario files
            scenario_idx=$(((instance - 1) % ${#SCENARIO_FILES[@]}))
            scenario_file="${SCENARIO_FILES[$scenario_idx]}"
            
            output_prefix="$OUTPUT_DIR/${algo_variant}_${agent_count}agents_instance${instance}"
            
            result=$(run_test "$algo_variant" "$agent_count" "$scenario_file" "$output_prefix" "$use_pruning")
            IFS=',' read -r success runtime planned_agents <<< "$result"
            
            # Validate variables and set defaults if empty
            success=${success:-0}
            runtime=${runtime:-$TIMEOUT}
            
            successes+=($success)
            runtimes+=($runtime)
            planned_agents_list+=($planned_agents)
            
            if [[ "$success" -eq 0 ]]; then
                ((timeout_count++))
                echo -e "    ${RED}TIMEOUT/FAILED${NC}"
            else
                echo -e "    ${GREEN}SUCCESS${NC} - Runtime: ${runtime}s"
            fi
        done
        
        # Calculate final metrics
        total_success=0
        total_runtime=0
        total_planned_agents=0
        
        for ((i=0; i<num_instances; i++)); do
            total_success=$((total_success + successes[i]))
            total_runtime=$(echo "$total_runtime + ${runtimes[i]}" | bc -l)
            total_planned_agents=$((total_planned_agents + planned_agents_list[i]))
        done
        
        # Metric 1: Success rate (percentage of instances solved)
        success_rate=$(echo "scale=2; $total_success * 100 / $num_instances" | bc -l)
        
        # Metric 2: Average runtime (including timeout for failed instances)
        avg_runtime=$(echo "scale=2; $total_runtime / $num_instances" | bc -l)
        
        # Metric 3: Standard deviation of runtime
        runtime_variance=0
        for ((i=0; i<num_instances; i++)); do
            diff=$(echo "${runtimes[i]} - $avg_runtime" | bc -l)
            runtime_variance=$(echo "$runtime_variance + ($diff * $diff)" | bc -l)
        done
        
        if [ "$num_instances" -gt 1 ]; then
            std_runtime=$(echo "scale=2; sqrt($runtime_variance / ($num_instances - 1))" | bc -l)
        else
            std_runtime="0.00"
        fi
        
        # Metric 4: Average planned agents per instance (rounded to integer)
        avg_planned_agents=$(echo "scale=0; ($total_planned_agents + $num_instances/2) / $num_instances" | bc -l)
        
        # Combine runtime with std deviation
        runtime_with_std="${avg_runtime} ± ${std_runtime}"
        
        # Log results
        echo "$algo_variant,$agent_count,$success_rate,$runtime_with_std,$avg_planned_agents" >> "$OUTPUT_DIR/$RESULTS_FILE"
        
        echo -e "  ${YELLOW}Summary: Success Rate: ${success_rate}%, Runtime: ${runtime_with_std}s${NC}"
        echo ""
        
                # Clean up arrays
        unset successes
        unset runtimes
        unset planned_agents_list
    done
    
    echo ""
done

echo -e "${GREEN}=== Experiment 2 Complete ===${NC}"
echo -e "${GREEN}Results saved to: $OUTPUT_DIR/$RESULTS_FILE${NC}"

# Generate summary table
echo ""
echo -e "${BLUE}=== SUMMARY TABLE ===${NC}"
echo "Algorithm        | Agents | Success Rate (%) | Runtime (s)*        | Avg Planned Agents"
echo "-----------------|--------|------------------|---------------------|-------------------"

# Read and format results
while IFS=',' read -r algorithm agents success_rate runtime avg_planned_agents; do
    if [[ $algorithm != "Algorithm" ]]; then  # Skip header
        printf "%-16s | %6s | %16s | %19s | %18s\n" "$algorithm" "$agents" "$success_rate" "$runtime" "$avg_planned_agents"
    fi
done < "$OUTPUT_DIR/$RESULTS_FILE"

echo ""
echo -e "${YELLOW}* Runtime: Failed instances (not all agents planned) use timeout value (${TIMEOUT}s)${NC}"
echo ""
echo -e "${YELLOW}Note: This experiment compares PP performance with and without pruning.${NC}"
echo -e "${YELLOW}Pruning affects the SIPP pathfinding used in Priority Planning.${NC}"
