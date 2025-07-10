#!/bin/bash

# Run both experiments for AAMAS conference submission
# Compares PP-only vs InitLNS+PP approaches

echo "=== Running Both Experiments for AAMAS Submission ==="
echo "Timestamp: $(date)"
echo ""

# Configuration
OUTPUT_DIR="run_experiments/results"
mkdir -p "${OUTPUT_DIR}"

# Backup any existing results
if [[ -f "${OUTPUT_DIR}/experiment1_results.csv" ]]; then
    timestamp=$(date +%Y%m%d_%H%M%S)
    mv "${OUTPUT_DIR}/experiment1_results.csv" "${OUTPUT_DIR}/experiment1_results_backup_${timestamp}.csv"
    echo "Backed up existing results to experiment1_results_backup_${timestamp}.csv"
fi

echo "=== Experiment 1: PP Only (initLNS=false) ==="
echo "Running prioritized planning without initial LNS..."

# Modify the script to use initLNS=false
sed 's/--initLNS=true/--initLNS=false/g' run_experiments/run_experiment1.sh > run_experiments/temp_experiment_no_init.sh
chmod +x run_experiments/temp_experiment_no_init.sh

# Run the experiment
./run_experiments/temp_experiment_no_init.sh

# Save results with specific name
if [[ -f "${OUTPUT_DIR}/experiment1_results.csv" ]]; then
    cp "${OUTPUT_DIR}/experiment1_results.csv" "${OUTPUT_DIR}/experiment1_results_no_init.csv"
    cp "${OUTPUT_DIR}/experiment1_summary.csv" "${OUTPUT_DIR}/experiment1_summary_no_init.csv"
    echo "Saved PP-only results"
fi

echo ""
echo "=== Experiment 2: InitLNS + PP (initLNS=true) ==="
echo "Running with initial LNS followed by prioritized planning..."

# Modify the script to use initLNS=true and update the CSV extraction
sed 's/--initLNS=false/--initLNS=true/g; s/"false"/"true"/g' run_experiments/run_experiment1.sh > run_experiments/temp_experiment_with_init.sh
chmod +x run_experiments/temp_experiment_with_init.sh

# Run the experiment
./run_experiments/temp_experiment_with_init.sh

# Save results with specific name
if [[ -f "${OUTPUT_DIR}/experiment1_results.csv" ]]; then
    cp "${OUTPUT_DIR}/experiment1_results.csv" "${OUTPUT_DIR}/experiment1_results_with_init.csv"
    cp "${OUTPUT_DIR}/experiment1_summary.csv" "${OUTPUT_DIR}/experiment1_summary_with_init.csv"
    echo "Saved InitLNS+PP results"
fi

# Clean up temporary scripts
rm -f run_experiments/temp_experiment_*.sh

echo ""
echo "=== Generating Plots and Tables for AAMAS ==="

# Check if Python is available
if command -v python3 &> /dev/null; then
    echo "Generating publication-quality plots and tables..."
    python3 run_experiments/generate_plots.py
    
    echo ""
    echo "=== AAMAS Submission Package Ready ==="
    echo "Generated files in ${OUTPUT_DIR}/plots/:"
    ls -la "${OUTPUT_DIR}/plots/" 2>/dev/null || echo "No plots directory found"
    
    echo ""
    echo "Key files for your AAMAS paper:"
    echo "1. Scalability plots: scalability_success_rate.png, scalability_runtime.png"
    echo "2. Heatmaps: heatmap_success_*.png, heatmap_runtime_*.png"
    echo "3. Algorithm comparison: algorithm_comparison_success.png"
    echo "4. Statistical analysis: performance_summary.csv, statistical_significance.csv"
    echo "5. LaTeX table: results_table.tex"
    
else
    echo "Python3 not found. Please install Python3 and required packages:"
    echo "pip install pandas numpy matplotlib seaborn scipy"
    echo "Then run: python3 run_experiments/generate_plots.py"
fi

echo ""
echo "=== Experiment Summary ==="
echo "Both experiments completed!"
echo "Results saved to:"
echo "  - PP Only: ${OUTPUT_DIR}/experiment1_results_no_init.csv"
echo "  - InitLNS+PP: ${OUTPUT_DIR}/experiment1_results_with_init.csv"
echo ""
echo "Next steps for AAMAS submission:"
echo "1. Review the generated plots and tables"
echo "2. Include key figures in your paper"
echo "3. Use the LaTeX table for results presentation"
echo "4. Analyze statistical significance results"
echo "5. Discuss scalability findings and algorithm comparison"

echo ""
echo "Completed at: $(date)" 