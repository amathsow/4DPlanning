#!/usr/bin/env python3

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import seaborn as sns
from scipy import stats
import os

# Set style for publication-quality plots
plt.style.use('default')
sns.set_palette("husl")

# Configure matplotlib for high-quality output
plt.rcParams.update({
    'figure.dpi': 300,
    'savefig.dpi': 600,
    'font.size': 12,
    'axes.titlesize': 14,
    'axes.labelsize': 12,
    'xtick.labelsize': 10,
    'ytick.labelsize': 10,
    'legend.fontsize': 10,
    'figure.titlesize': 16,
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


def wilson_confidence_interval(successes, trials, confidence=0.95):
    """Calculate Wilson score confidence interval for success rate"""
    if trials == 0:
        return 0, 0
    
    z = stats.norm.ppf(1 - (1 - confidence) / 2)
    p = successes / trials
    n = trials
    
    denominator = 1 + z**2 / n
    center = (p + z**2 / (2 * n)) / denominator
    margin = z * np.sqrt((p * (1 - p) + z**2 / (4 * n)) / n) / denominator
    
    return max(0, center - margin), min(1, center + margin)


def create_success_rate_plot(df_summary, output_dir):
    """Create success rate vs NFZ count plot for Experiment 3A"""
    print("Creating success rate vs NFZ count plot...")
    
    # Filter for Experiment 3A (30 agents)
    exp_3a = df_summary[df_summary['Experiment'] == '3A'].copy()
    
    if exp_3a.empty:
        print("No data found for Experiment 3A")
        return
    
    # Create figure
    fig, ax = plt.subplots(1, 1, figsize=(10, 6))
    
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
        
        # Calculate confidence intervals
        ci_lower = []
        ci_upper = []
        for _, row in alg_data.iterrows():
            successes = int(row['Success_Rate'] * row['Total_Instances'] / 100)
            trials = int(row['Total_Instances'])
            lower, upper = wilson_confidence_interval(successes, trials)
            ci_lower.append(lower * 100)
            ci_upper.append(upper * 100)
        
        ci_lower = np.array(ci_lower)
        ci_upper = np.array(ci_upper)
        
        # Plot line with confidence intervals using shared style mapping
        label = algorithm_names.get(algorithm, algorithm)
        color = ALGO_COLOR_MAP.get(algorithm, '#333333')
        marker = ALGO_MARKER_MAP.get(algorithm, 'o')
        ax.plot(x, y, marker=marker, color=color, label=label, linewidth=2, markersize=8)
        ax.fill_between(x, ci_lower, ci_upper, alpha=0.2, color=color)
    
    # Customize plot
    ax.set_xlabel('Number of No-Fly Zones (NFZs)', fontsize=12)
    ax.set_ylabel('Success Rate (%)', fontsize=12)
    ax.set_title('Algorithm Performance vs NFZ Count\n(50 agents, 5% obstacles)', fontsize=14)
    
    # Set axis limits and ticks
    ax.set_xlim(0.5, 4.5)
    ax.set_ylim(0, 105)
    ax.set_xticks([1, 2, 4])
    ax.grid(True, alpha=0.3)
    
    # Legend
    ax.legend(loc='best', frameon=True, fancybox=True, shadow=True)
    
    # Save plot
    plt.tight_layout()
    success_rate_file = os.path.join(output_dir, 'nfz_success_rate_vs_count.pdf')
    plt.savefig(success_rate_file, dpi=600, bbox_inches='tight')
    plt.savefig(success_rate_file.replace('.pdf', '.png'), dpi=300, bbox_inches='tight')
    print(f"Success rate plot saved to: {success_rate_file}")
    
    plt.show()


def create_runtime_plot(df_summary, output_dir):
    """Create runtime vs NFZ count plot for Experiment 3B"""
    print("Creating runtime vs NFZ count plot...")
    
    # Filter for Experiment 3B (1000 agents)
    exp_3b = df_summary[df_summary['Experiment'] == '3B'].copy()
    
    if exp_3b.empty:
        print("No data found for Experiment 3B")
        return
    
    # Create figure
    fig, ax = plt.subplots(1, 1, figsize=(10, 6))
    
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
        y = alg_data['Avg_Runtime']
        
        label = algorithm_names_3b.get(algorithm, algorithm)
        color = ALGO_COLOR_MAP.get(algorithm, '#2ca02c')
        marker = ALGO_MARKER_MAP.get(algorithm, 'o')
        ax.plot(x, y, marker=marker, color=color, label=label, linewidth=2, markersize=8)
    
    # Customize plot
    ax.set_xlabel('Number of No-Fly Zones (NFZs)', fontsize=12)
    ax.set_ylabel('Average Runtime (seconds)', fontsize=12)
    ax.set_title('DTAPP-IICR Runtime vs NFZ Count\n(1000 agents, 5% obstacles)', fontsize=14)
    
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
    ax.legend(loc='best', frameon=True, fancybox=True, shadow=True)
    
    # Save plot
    plt.tight_layout()
    runtime_file = os.path.join(output_dir, 'nfz_runtime_vs_count.pdf')
    plt.savefig(runtime_file, dpi=600, bbox_inches='tight')
    plt.savefig(runtime_file.replace('.pdf', '.png'), dpi=300, bbox_inches='tight')
    print(f"Runtime plot saved to: {runtime_file}")
    
    plt.show()


def create_combined_analysis_plot(df_summary, output_dir):
    """Create a combined plot showing both experiments"""
    print("Creating combined analysis plot...")
    
    # Create figure with subplots and increase spacing between them
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 5))
    plt.subplots_adjust(wspace=0.55)
    
    # === Left plot: Success Rate vs NFZ Count (Experiment 3A) ===
    exp_3a = df_summary[df_summary['Experiment'] == '3A'].copy()
    
    if not exp_3a.empty:
        algorithm_names = {
            'PP_WithPruning': 'PP',
            'PP_NoPruning': 'PP (W/O)',
            'DTAPP_IICR_WithPruning': 'DTAPP-IICR',
            'DTAPP_IICR_NoPruning': 'DTAPP-IICR (W/O)'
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
            ax1.plot(x, y, marker=marker, color=color, label=label, linewidth=2, markersize=6)
        
        ax1.set_xlabel('Number of NFZs', fontsize=11)
        ax1.set_ylabel('Success Rate (%)', fontsize=11)
        ax1.set_title('(a) Success Rate vs NFZ Count\n50 agents, 5% obstacles', fontsize=12)
        ax1.set_xlim(0.5, 4.5)
        ax1.set_ylim(0, 105)
        ax1.set_xticks([1, 2, 4])
        ax1.grid(True, alpha=0.3)
        ax1.legend(loc='best', fontsize=9)
    
    # === Right plot: Runtime vs NFZ Count (Experiment 3B) ===
    exp_3b = df_summary[df_summary['Experiment'] == '3B'].copy()
    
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
            y = alg_data['Avg_Runtime']
            
            label = algorithm_names_3b.get(algorithm, algorithm)
            color = ALGO_COLOR_MAP.get(algorithm, '#2ca02c')
            marker = ALGO_MARKER_MAP.get(algorithm, 'o')
            ax2.plot(x, y, marker=marker, color=color, label=label, linewidth=2, markersize=6)
        
        ax2.set_xlabel('Number of NFZs', fontsize=11)
        ax2.set_ylabel('Average Runtime (seconds)', fontsize=11)
        ax2.set_title('(b) Runtime vs NFZ Count\n1000 agents, 5% obstacles', fontsize=12)
        ax2.set_xlim(0.5, 4.5)
        ax2.set_xticks([1, 2, 4])
        ax2.grid(True, alpha=0.3)
        ax2.legend(loc='best', fontsize=9)
    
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
    
    # Create output directory
    os.makedirs(results_dir, exist_ok=True)
    
    # Print summary statistics
    print_summary_statistics(df_summary)
    
    # Generate plots
    print("\nGenerating NFZ experiment plots...")
    
    # Individual plots
    create_success_rate_plot(df_summary, results_dir)
    create_runtime_plot(df_summary, results_dir)
    
    # Combined analysis plot
    create_combined_analysis_plot(df_summary, results_dir)
    
    print(f"\n=== NFZ PLOTTING COMPLETE ===")
    print(f"All plots saved to: {results_dir}/")
    print("Generated files:")
    print("  - nfz_success_rate_vs_count.pdf/png") 
    print("  - nfz_runtime_vs_count.pdf/png") 
    print("  - nfz_combined_analysis.pdf/png")


if __name__ == "__main__":
    main() 