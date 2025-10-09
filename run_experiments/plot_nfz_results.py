#!/usr/bin/env python3

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import seaborn as sns
from scipy import stats
import os
import re
from pathlib import Path

# Set style for publication-quality plots
plt.style.use('default')
sns.set_palette("husl")

# Configure matplotlib for high-quality output
plt.rcParams.update({
    'figure.dpi': 300,
    'font.family': 'serif',
    'savefig.dpi': 600,
    'font.size': 16,
    'axes.titlesize': 18,
    'axes.labelsize': 16,
    'xtick.labelsize': 14,
    'ytick.labelsize': 14,
    'legend.fontsize': 14,
    'figure.titlesize': 20,
    'lines.linewidth': 2,
    'lines.markersize': 8
})

# Shared algorithm style mapping to ensure consistent colors/markers across plots
ALGO_COLOR_MAP = {
    'PP_WithPruning': '#1f77b4',          # blue
    'PP_NoPruning': '#ff7f0e',            # orange
    'DTAPP_IICR_WithPruning': '#2ca02c',  # green
    'DTAPP_IICR_NoPruning': '#d62728'     # red
}
ALGO_MARKER_MAP = {
    'PP_WithPruning': 'o',
    'PP_NoPruning': 's',
    'DTAPP_IICR_WithPruning': '^',
    'DTAPP_IICR_NoPruning': 'v'
}


def parse_log_file_runtime(log_file_path):
    """Extract runtime from a single log file"""
    try:
        with open(log_file_path, 'r') as f:
            content = f.read()
        
        # Look for runtime pattern at the end of the file
        runtime_match = re.search(r'runtime = ([\d.]+)', content)
        if runtime_match:
            return float(runtime_match.group(1))
        else:
            return None
    except Exception as e:
        print(f"Error parsing {log_file_path}: {e}")
        return None

def load_runtime_data_from_logs(results_dir):
    """Load individual runtime data from log files and calculate statistics"""
    log_dir = Path(results_dir)
    runtime_data = []
    
    # Pattern to parse log file names: EXP_ALGORITHM_AGENTSagents_NFZnfz_instanceINST.log
    # Need to handle cases like: 3B_DTAPP_IICR_NoPruning_1000agents_1nfz_instance0.log
    log_pattern = r'(\d\w)_(.+?)_(\d+)agents_(\d+)nfz_instance(\d+)\.log'
    
    for log_file in log_dir.glob('*.log'):
        match = re.match(log_pattern, log_file.name)
        if match:
            experiment = match.group(1)
            algorithm_full = match.group(2)
            agents = int(match.group(3))
            nfz_count = int(match.group(4))
            instance = int(match.group(5))
            
            # Algorithm name is already complete from the middle part
            algorithm = algorithm_full
            
            # Parse runtime
            runtime = parse_log_file_runtime(log_file)
            if runtime is not None:
                runtime_data.append({
                    'Experiment': experiment,
                    'Algorithm': algorithm,
                    'Agent_Count': agents,
                    'NFZ_Count': nfz_count,
                    'Instance': instance,
                    'Runtime': runtime
                })
    
    return pd.DataFrame(runtime_data)

def calculate_runtime_statistics(runtime_df):
    """Calculate mean, std, and confidence intervals for runtime data"""
    stats_data = []
    
    # Group by experiment, algorithm, agent count, and NFZ count
    for (exp, alg, agents, nfz), group in runtime_df.groupby(['Experiment', 'Algorithm', 'Agent_Count', 'NFZ_Count']):
        runtimes = group['Runtime'].values
        n_instances = len(runtimes)
        
        if n_instances > 0:
            mean_runtime = np.mean(runtimes)
            std_runtime = np.std(runtimes, ddof=1) if n_instances > 1 else 0
            
            # Calculate 95% CI
            if n_instances > 1 and std_runtime > 0:
                t_critical = stats.t.ppf(0.975, df=n_instances - 1)
                margin_error = t_critical * (std_runtime / np.sqrt(n_instances))
                ci_lower = mean_runtime - margin_error
                ci_upper = mean_runtime + margin_error
            else:
                ci_lower = mean_runtime
                ci_upper = mean_runtime
            
            stats_data.append({
                'Experiment': exp,
                'Algorithm': alg,
                'Agent_Count': agents,
                'NFZ_Count': nfz,
                'Mean_Runtime': mean_runtime,
                'Std_Runtime': std_runtime,
                'CI_Lower': ci_lower,
                'CI_Upper': ci_upper,
                'N_Instances': n_instances
            })
    
    return pd.DataFrame(stats_data)

def calculate_runtime_confidence_interval(mean_runtime, std_runtime, n_instances, confidence=0.95):
    """Calculate 95% confidence interval for runtime using t-distribution"""
    if n_instances <= 1 or std_runtime == 0:
        return mean_runtime, mean_runtime
    
    # Calculate 95% CI using t-distribution
    t_critical = stats.t.ppf((1 + confidence) / 2, df=n_instances - 1)
    margin_error = t_critical * (std_runtime / np.sqrt(n_instances))
    
    ci_lower = mean_runtime - margin_error
    ci_upper = mean_runtime + margin_error
    
    return ci_lower, ci_upper


def create_success_rate_plot(df_summary, output_dir):
    """Create success rate vs NFZ count plot for Experiment 3A"""
    print("Creating success rate vs NFZ count plot...")
    
    # Filter for Experiment 3A (30 agents)
    exp_3a = df_summary[df_summary['Experiment'] == '3A'].copy()
    
    if exp_3a.empty:
        print("No data found for Experiment 3A")
        return
    
    # Create figure
    fig, ax = plt.subplots(1, 1, figsize=(12, 5))
    
    # Algorithm names for legend (clean up names)
    algorithm_names = {
        'PP_WithPruning': 'PP',
        'PP_NoPruning': 'PP (W/O)',
        'DTAPP_IICR_WithPruning': 'DTAPP-IICR',
        'DTAPP_IICR_NoPruning': 'DTAPP-IICR (W/O)'
    }
    
    # Plot each algorithm
    for algorithm in exp_3a['Algorithm'].unique():
        alg_data = exp_3a[exp_3a['Algorithm'] == algorithm].sort_values('NFZ_Count')
        
        if alg_data.empty:
            continue
        
        x = alg_data['NFZ_Count']
        y = alg_data['Success_Rate']
        
        # Plot line using shared style mapping (no confidence intervals for success rate)
        label = algorithm_names.get(algorithm, algorithm)
        color = ALGO_COLOR_MAP.get(algorithm, '#333333')
        marker = ALGO_MARKER_MAP.get(algorithm, 'o')
        ax.plot(x, y, marker=marker, color=color, label=label, linewidth=2, markersize=8)
    
    # Customize plot
    ax.set_xlabel('Number of No-Fly Zones (NFZs)', fontsize=16)
    ax.set_ylabel('Success Rate (%)', fontsize=16)
    ax.set_title('Algorithm Performance vs NFZ Count\n(50 agents, 5% obstacles)', fontsize=18)
    
    # Set axis limits and ticks
    ax.set_xlim(0.5, 4.5)
    ax.set_ylim(0, 105)
    ax.set_xticks([1, 2, 4])
    ax.grid(True, alpha=0.3)
    
    # Legend
    ax.legend(loc='best', frameon=True, fancybox=True, shadow=True, fontsize=14)
    
    # Save plot
    plt.tight_layout()
    success_rate_file = os.path.join(output_dir, 'nfz_success_rate_vs_count.pdf')
    plt.savefig(success_rate_file, dpi=600, bbox_inches='tight')
    plt.savefig(success_rate_file.replace('.pdf', '.png'), dpi=300, bbox_inches='tight')
    print(f"Success rate plot saved to: {success_rate_file}")
    
    plt.show()


def create_runtime_plot(df_summary, output_dir, runtime_stats_df=None):
    """Create runtime vs NFZ count plot for Experiment 3B"""
    print("Creating runtime vs NFZ count plot...")
    
    # Use runtime statistics if available, otherwise fall back to summary
    if runtime_stats_df is not None:
        exp_3b = runtime_stats_df[runtime_stats_df['Experiment'] == '3B'].copy()
        use_detailed_stats = True
    else:
        exp_3b = df_summary[df_summary['Experiment'] == '3B'].copy()
        use_detailed_stats = False
    
    if exp_3b.empty:
        print("No data found for Experiment 3B")
        return
    
    # Create figure
    fig, ax = plt.subplots(1, 1, figsize=(12, 5))
    
    # Algorithm names for legend (distinguish with/without pruning)
    algorithm_names_3b = {
        'DTAPP_IICR_WithPruning': 'DTAPP-IICR',
        'DTAPP_IICR_NoPruning': 'DTAPP-IICR (W/O)'
    }
    
    # Plot DTAPP-IICR runtime with shared colors/markers
    for algorithm in exp_3b['Algorithm'].unique():
        alg_data = exp_3b[exp_3b['Algorithm'] == algorithm].sort_values('NFZ_Count')
        
        if alg_data.empty:
            continue
        
        x = alg_data['NFZ_Count']
        
        if use_detailed_stats:
            y = alg_data['Mean_Runtime']
            ci_lower = alg_data['CI_Lower']
            ci_upper = alg_data['CI_Upper']
        else:
            y = alg_data['Avg_Runtime']
            # Calculate confidence intervals for runtime if std data available
            ci_lower = []
            ci_upper = []
            for _, row in alg_data.iterrows():
                if 'Std_Runtime' in row and 'Total_Instances' in row:
                    lower, upper = calculate_runtime_confidence_interval(
                        row['Avg_Runtime'], row['Std_Runtime'], row['Total_Instances']
                    )
                    ci_lower.append(lower)
                    ci_upper.append(upper)
                else:
                    # Fallback if std data not available
                    ci_lower.append(row['Avg_Runtime'])
                    ci_upper.append(row['Avg_Runtime'])
            
            ci_lower = np.array(ci_lower)
            ci_upper = np.array(ci_upper)
        
        label = algorithm_names_3b.get(algorithm, algorithm)
        color = ALGO_COLOR_MAP.get(algorithm, '#2ca02c')
        marker = ALGO_MARKER_MAP.get(algorithm, 'o')
        ax.plot(x, y, marker=marker, color=color, label=label, linewidth=2, markersize=8)
        
        # Add error bars or confidence intervals
        if use_detailed_stats or any(ci_lower != ci_upper):
            ax.fill_between(x, ci_lower, ci_upper, alpha=0.2, color=color)
            # Also add error bars for better visibility
            ax.errorbar(x, y, yerr=[y - ci_lower, ci_upper - y], 
                       fmt='none', color=color, capsize=5, capthick=2)
    
    # Customize plot
    ax.set_xlabel('Number of No-Fly Zones (NFZs)', fontsize=16)
    ax.set_ylabel('Average Runtime (seconds)', fontsize=16)
    ax.set_title('DTAPP-IICR Runtime vs NFZ Count\n(1000 agents, 5% obstacles)', fontsize=18)
    
    # Set axis limits and ticks
    ax.set_xlim(0.5, 4.5)
    ax.set_xticks([1, 2, 4])
    ax.grid(True, alpha=0.3)
    
    # Format y-axis for runtime
    if ax.get_ylim()[1] > 60:
        # Convert to minutes if runtime is large
        y_ticks = ax.get_yticks()
        ax.set_yticklabels([f'{int(t/60)}m {int(t%60)}s' if t >= 60 else f'{int(t)}s' for t in y_ticks])
    
    # Legend
    ax.legend(loc='best', frameon=True, fancybox=True, shadow=True, fontsize=14)
    
    # Save plot
    plt.tight_layout()
    runtime_file = os.path.join(output_dir, 'nfz_runtime_vs_count.pdf')
    plt.savefig(runtime_file, dpi=600, bbox_inches='tight')
    plt.savefig(runtime_file.replace('.pdf', '.png'), dpi=300, bbox_inches='tight')
    print(f"Runtime plot saved to: {runtime_file}")
    
    plt.show()


def create_combined_analysis_plot(df_summary, output_dir, runtime_stats_df=None):
    """Create a combined plot showing both experiments"""
    print("Creating combined analysis plot...")
    
    # Create figure with subplots and increase spacing between them
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 6))
    plt.subplots_adjust(wspace=0.55)
    
    # === Left plot: Success Rate vs NFZ Count (Experiment 3A) ===
    exp_3a = df_summary[df_summary['Experiment'] == '3A'].copy()
    
    if not exp_3a.empty:
        algorithm_names = {
            'PP_WithPruning': 'PP',
            'PP_NoPruning': 'PP (W/O)',
            'DTAPP_IICR_WithPruning': 'DTAPP-IICR',
            'DTAPP_IICR_NoPruning': 'DTAPP-IICR\n(W/O)'
        }
        
        for algorithm in exp_3a['Algorithm'].unique():
            alg_data = exp_3a[exp_3a['Algorithm'] == algorithm].sort_values('NFZ_Count')
            if alg_data.empty:
                continue

            x = alg_data['NFZ_Count']
            y = alg_data['Success_Rate']

            label = algorithm_names.get(algorithm, algorithm)
            color = ALGO_COLOR_MAP.get(algorithm, '#333333')
            marker = ALGO_MARKER_MAP.get(algorithm, 'o')

            # Línea discontinua para versiones (W/O)
            if "NoPruning" in algorithm or "(W/O)" in label:
                linestyle = "-"
                linewidth = 2
                markersize = 10
            else:
                linestyle = ":"
                linewidth = 4
                markersize = 8

            ax1.plot(
                x, y,
                marker=marker,
                color=color,
                linestyle=linestyle,
                label=label,
                linewidth=linewidth,
                markersize=markersize
            )

        
        ax1.set_xlabel('Number of NFZs', fontsize=22, fontweight='bold')
        ax1.set_ylabel('Success Rate (%)', fontsize=23, fontweight='bold')
        ax1.set_xlim(0.5, 4.5)
        ax1.set_ylim(0, 102)
        ax1.set_xticks([1, 2, 4])
        ax1.tick_params(axis='both', which='major', labelsize=22)
        ax1.grid(True, alpha=0.3)
        ax1.legend(loc='best', fontsize=18)
    
    # === Right plot: Runtime vs NFZ Count (Experiment 3B) ===
    # Use runtime statistics if available, otherwise fall back to summary
    if runtime_stats_df is not None:
        exp_3b = runtime_stats_df[runtime_stats_df['Experiment'] == '3B'].copy()
        use_detailed_stats = True
    else:
        exp_3b = df_summary[df_summary['Experiment'] == '3B'].copy()
        use_detailed_stats = False
    
    if not exp_3b.empty:
        # Algorithm names for legend (distinguish with/without pruning)
        algorithm_names_3b = {
            'DTAPP_IICR_WithPruning': 'DTAPP-IICR',
            'DTAPP_IICR_NoPruning': 'DTAPP-IICR (W/O)'
        }
        
        for algorithm in exp_3b['Algorithm'].unique():
            alg_data = exp_3b[exp_3b['Algorithm'] == algorithm].sort_values('NFZ_Count')
            
            if alg_data.empty:
                continue
            
            x = alg_data['NFZ_Count']
            
            if use_detailed_stats:
                y = alg_data['Mean_Runtime']
                ci_lower = alg_data['CI_Lower']
                ci_upper = alg_data['CI_Upper']
            else:
                y = alg_data['Avg_Runtime']
                # Calculate confidence intervals for runtime if std data available
                ci_lower = []
                ci_upper = []
                for _, row in alg_data.iterrows():
                    if 'Std_Runtime' in row and 'Total_Instances' in row:
                        lower, upper = calculate_runtime_confidence_interval(
                            row['Avg_Runtime'], row['Std_Runtime'], row['Total_Instances']
                        )
                        ci_lower.append(lower)
                        ci_upper.append(upper)
                    else:
                        # Fallback if std data not available
                        ci_lower.append(row['Avg_Runtime'])
                        ci_upper.append(row['Avg_Runtime'])
                
                ci_lower = np.array(ci_lower)
                ci_upper = np.array(ci_upper)
            
            label = algorithm_names_3b.get(algorithm, algorithm)
            color = ALGO_COLOR_MAP.get(algorithm, '#2ca02c')
            marker = ALGO_MARKER_MAP.get(algorithm, 'o')
            ax2.plot(x, y, marker=marker, color=color, label=label, linewidth=3, markersize=8)
            
            # Add error bars or confidence intervals
            if use_detailed_stats or any(ci_lower != ci_upper):
                ax2.fill_between(x, ci_lower, ci_upper, alpha=0.2, color=color)
                # Also add error bars for better visibility
                ax2.errorbar(x, y, yerr=[y - ci_lower, ci_upper - y], 
                           fmt='none', color=color, capsize=3, capthick=1)
        
        ax2.set_xlabel('Number of NFZs', fontsize=22, fontweight='bold')
        ax2.set_ylabel('Average Runtime (sec)', fontsize=23, fontweight='bold')
        ax2.set_xlim(0.5, 4.5)
        ax2.set_xticks([1, 2, 4])
        ax2.tick_params(axis='both', which='major', labelsize=22)
        ax2.grid(True, alpha=0.3)
        ax2.legend(loc='best', fontsize=18)
        
    
        
    # === Etiquetas (a) y (b) centradas debajo de cada subplot ===
    ax1.text(0.5, -0.22, "a)", transform=ax1.transAxes,
             fontsize=24, fontweight='bold', ha='center', va='top')
    ax2.text(0.5, -0.22, "b)", transform=ax2.transAxes,
             fontsize=24, fontweight='bold', ha='center', va='top')

    # Save combined plot
    plt.tight_layout()
    combined_file = os.path.join(output_dir, 'nfz_combined_analysis.pdf')

    
    # Save combined plot
    plt.tight_layout()
    combined_file = os.path.join(output_dir, 'nfz_combined_analysis.pdf')
    plt.savefig(combined_file, dpi=600, bbox_inches='tight')
    plt.savefig(combined_file.replace('.pdf', '.png'), dpi=300, bbox_inches='tight')
    print(f"Combined analysis plot saved to: {combined_file}")
    
    plt.show()


def print_summary_statistics(df_summary):
    """Print summary statistics for both experiments"""
    print("\n=== NFZ EXPERIMENT SUMMARY STATISTICS ===")
    
    # Experiment 3A Summary
    exp_3a = df_summary[df_summary['Experiment'] == '3A']
    if not exp_3a.empty:
        print("\nExperiment 3A: Success Rate vs NFZ Count (30 agents)")
        print("-" * 60)
        for algorithm in exp_3a['Algorithm'].unique():
            alg_data = exp_3a[exp_3a['Algorithm'] == algorithm].sort_values('NFZ_Count')
            print(f"\n{algorithm}:")
            for _, row in alg_data.iterrows():
                nfz = int(row['NFZ_Count'])
                success = row['Success_Rate']
                instances = int(row['Total_Instances'])
                print(f"  {nfz} NFZs: {success:.1f}% success ({instances} instances)")
    
    # Experiment 3B Summary
    exp_3b = df_summary[df_summary['Experiment'] == '3B']
    if not exp_3b.empty:
        print("\nExperiment 3B: Runtime vs NFZ Count (1000 agents)")
        print("-" * 60)
        for algorithm in exp_3b['Algorithm'].unique():
            alg_data = exp_3b[exp_3b['Algorithm'] == algorithm].sort_values('NFZ_Count')
            print(f"\n{algorithm}:")
            for _, row in alg_data.iterrows():
                nfz = int(row['NFZ_Count'])
                runtime = row['Avg_Runtime']
                success = row['Success_Rate']
                instances = int(row['Total_Instances'])
                print(f"  {nfz} NFZs: {runtime:.1f}s runtime, {success:.1f}% success ({instances} instances)")


def main():
    """Main function to generate NFZ experiment plots"""
    
    # File paths
    results_dir = "nfz_results"
    summary_file = os.path.join(results_dir, "nfz_summary.csv")
    
    # Check if results exist
    if not os.path.exists(summary_file):
        print(f"Error: Results file not found: {summary_file}")
        print("Please run './run_nfz_experiments.sh' first to generate results.")
        return
    
    # Load data
    print("Loading NFZ experiment results...")
    try:
        df_summary = pd.read_csv(summary_file)
        print(f"Loaded {len(df_summary)} result configurations")
    except Exception as e:
        print(f"Error loading results: {e}")
        return
    
    # Load detailed runtime statistics from log files
    print("Parsing individual log files for detailed runtime statistics...")
    try:
        runtime_df = load_runtime_data_from_logs(results_dir)
        runtime_stats_df = calculate_runtime_statistics(runtime_df)
        print(f"Parsed {len(runtime_df)} individual runtime measurements")
        print(f"Calculated statistics for {len(runtime_stats_df)} configurations")
    except Exception as e:
        print(f"Warning: Could not parse log files for detailed statistics: {e}")
        runtime_stats_df = None
    
    # Create output directory
    os.makedirs(results_dir, exist_ok=True)
    
    # Print summary statistics
    print_summary_statistics(df_summary)
    
    # Generate plots
    print("\nGenerating NFZ experiment plots...")
    
    # Individual plots
    create_success_rate_plot(df_summary, results_dir)
    create_runtime_plot(df_summary, results_dir, runtime_stats_df)
    
    # Combined analysis plot
    create_combined_analysis_plot(df_summary, results_dir, runtime_stats_df)
    
    print(f"\n=== NFZ PLOTTING COMPLETE ===")
    print(f"All plots saved to: {results_dir}/")
    print("Generated files:")
    print("  - nfz_success_rate_vs_count.pdf/png") 
    print("  - nfz_runtime_vs_count.pdf/png") 
    print("  - nfz_combined_analysis.pdf/png")


if __name__ == "__main__":
    main() 