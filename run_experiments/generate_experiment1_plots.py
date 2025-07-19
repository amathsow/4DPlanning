#!/usr/bin/env python3
"""
Generate plots for Experiment 1 analysis
Reads experiment1_results.csv and creates three key plots:
1. Primary Success Rate Plot (faceted by obstacle density)
2. Success Rate Heatmap (one per algorithm)
3. Solution Quality Analysis (100% success only)
"""

import pandas as pd
import matplotlib.pyplot as plt
import seaborn as sns
import numpy as np
import os
from pathlib import Path

def load_experiment_data(results_file='results/experiment1_results.csv'):
    """Load and preprocess experiment results"""
    try:
        df = pd.read_csv(results_file)
        print(f"Loaded {len(df)} records from {results_file}")
        
        # Convert success rate to numeric if it's not already
        df['Success_Rate'] = pd.to_numeric(df['Success_Rate'], errors='coerce')
        df['Agent_Count'] = pd.to_numeric(df['Agent_Count'], errors='coerce')
        df['Runtime'] = pd.to_numeric(df['Runtime'], errors='coerce')
        df['Solution_Cost'] = pd.to_numeric(df['Solution_Cost'], errors='coerce')
        
        # Create a combined algorithm name for cleaner plotting
        df['Algorithm'] = df['Configuration']
        
        # Calculate cost per agent
        df['Cost_Per_Agent'] = df['Solution_Cost'] / df['Total_Agents']
        
        print("Data preprocessing complete")
        print(f"Obstacle densities: {sorted(df['Obstacle_Density'].unique())}")
        print(f"Agent counts: {sorted(df['Agent_Count'].unique())}")
        print(f"Algorithms: {sorted(df['Algorithm'].unique())}")
        
        return df
    except FileNotFoundError:
        print(f"Error: Could not find {results_file}")
        print("Please make sure you've run the experiment first.")
        return None
    except Exception as e:
        print(f"Error loading data: {e}")
        return None

def plot_success_rates(df, output_dir='results/plots'):
    """Plot 1: Primary Success Rate Plot (faceted by obstacle density)"""
    
    # Calculate mean success rate for each configuration
    success_data = df.groupby(['Obstacle_Density', 'Agent_Count', 'Algorithm'])['Success_Rate'].mean().reset_index()
    
    # Create the plot
    fig, axes = plt.subplots(2, 2, figsize=(15, 12))
    fig.suptitle('Success Rate Analysis by Obstacle Density', fontsize=16, fontweight='bold')
    
    densities = sorted(df['Obstacle_Density'].unique())
    algorithms = sorted(df['Algorithm'].unique())
    
    # Color palette for algorithms
    colors = plt.cm.Set1(np.linspace(0, 1, len(algorithms)))
    color_map = dict(zip(algorithms, colors))
    
    for i, density in enumerate(densities):
        row = i // 2
        col = i % 2
        ax = axes[row, col]
        
        density_data = success_data[success_data['Obstacle_Density'] == density]
        
        for algorithm in algorithms:
            alg_data = density_data[density_data['Algorithm'] == algorithm]
            if not alg_data.empty:
                ax.plot(alg_data['Agent_Count'], alg_data['Success_Rate'], 
                       marker='o', linewidth=2, markersize=6,
                       label=algorithm, color=color_map[algorithm])
        
        ax.set_title(f'{density} Obstacles', fontweight='bold')
        ax.set_xlabel('Number of Agents')
        ax.set_ylabel('Success Rate (%)')
        ax.set_ylim(0, 105)
        ax.grid(True, alpha=0.3)
        ax.legend()
    
    plt.tight_layout()
    
    # Save plot
    os.makedirs(output_dir, exist_ok=True)
    plt.savefig(f'{output_dir}/success_rate_analysis.png', dpi=300, bbox_inches='tight')
    plt.savefig(f'{output_dir}/success_rate_analysis.pdf', bbox_inches='tight')
    print(f"Saved success rate plot to {output_dir}/success_rate_analysis.png")
    plt.show()

def plot_success_heatmaps(df, output_dir='results/plots'):
    """Plot 2: Success Rate Heatmap (one per algorithm)"""
    
    # Calculate mean success rate for heatmap
    heatmap_data = df.groupby(['Obstacle_Density', 'Agent_Count', 'Algorithm'])['Success_Rate'].mean().reset_index()
    
    algorithms = sorted(df['Algorithm'].unique())
    
    fig, axes = plt.subplots(2, 2, figsize=(16, 12))
    fig.suptitle('Success Rate Heatmaps by Algorithm Configuration', fontsize=16, fontweight='bold')
    
    for i, algorithm in enumerate(algorithms):
        row = i // 2
        col = i % 2
        ax = axes[row, col]
        
        # Pivot data for heatmap
        alg_data = heatmap_data[heatmap_data['Algorithm'] == algorithm]
        pivot_data = alg_data.pivot(index='Obstacle_Density', columns='Agent_Count', values='Success_Rate')
        
        # Create heatmap
        sns.heatmap(pivot_data, annot=True, fmt='.1f', cmap='RdYlGn', 
                   vmin=0, vmax=100, ax=ax, cbar_kws={'label': 'Success Rate (%)'})
        
        ax.set_title(f'{algorithm}', fontweight='bold')
        ax.set_xlabel('Number of Agents')
        ax.set_ylabel('Obstacle Density')
    
    plt.tight_layout()
    
    # Save plot
    os.makedirs(output_dir, exist_ok=True)
    plt.savefig(f'{output_dir}/success_rate_heatmaps.png', dpi=300, bbox_inches='tight')
    plt.savefig(f'{output_dir}/success_rate_heatmaps.pdf', bbox_inches='tight')
    print(f"Saved heatmap plot to {output_dir}/success_rate_heatmaps.png")
    plt.show()

def plot_solution_quality(df, output_dir='results/plots'):
    """Plot 3: Solution Quality Analysis (100% success only)"""
    
    # Filter for 100% success rate only
    perfect_success = df[df['Success_Rate'] >= 99.9].copy()  # Use 99.9 to handle floating point precision
    
    if perfect_success.empty:
        print("Warning: No runs with 100% success rate found!")
        return
    
    print(f"Found {len(perfect_success)} runs with 100% success rate out of {len(df)} total runs")
    
    # Calculate statistics for cost analysis
    cost_data = perfect_success.groupby(['Obstacle_Density', 'Agent_Count', 'Algorithm']).agg({
        'Cost_Per_Agent': ['mean', 'std'],
        'Solution_Cost': ['mean', 'std']
    }).reset_index()
    
    # Flatten column names
    cost_data.columns = ['_'.join(col).strip('_') if col[1] else col[0] for col in cost_data.columns]
    
    # Create the plot
    fig, axes = plt.subplots(2, 2, figsize=(15, 12))
    fig.suptitle('Solution Quality Analysis (Complete Solutions Only)', fontsize=16, fontweight='bold')
    
    densities = sorted(df['Obstacle_Density'].unique())
    algorithms = sorted(df['Algorithm'].unique())
    
    # Color palette for algorithms
    colors = plt.cm.Set1(np.linspace(0, 1, len(algorithms)))
    color_map = dict(zip(algorithms, colors))
    
    for i, density in enumerate(densities):
        row = i // 2
        col = i % 2
        ax = axes[row, col]
        
        density_data = cost_data[cost_data['Obstacle_Density'] == density]
        
        for algorithm in algorithms:
            alg_data = density_data[density_data['Algorithm'] == algorithm]
            if not alg_data.empty:
                # Plot mean cost per agent with error bars
                ax.errorbar(alg_data['Agent_Count'], alg_data['Cost_Per_Agent_mean'],
                           yerr=alg_data['Cost_Per_Agent_std'], 
                           marker='o', linewidth=2, markersize=6,
                           label=algorithm, color=color_map[algorithm],
                           capsize=5, capthick=2)
        
        ax.set_title(f'{density} Obstacles', fontweight='bold')
        ax.set_xlabel('Number of Agents')
        ax.set_ylabel('Cost per Agent')
        ax.grid(True, alpha=0.3)
        ax.legend()
    
    plt.tight_layout()
    
    # Add annotation
    fig.text(0.5, 0.02, 'Note: Only runs with 100% success rate are included', 
             ha='center', fontsize=10, style='italic')
    
    # Save plot
    os.makedirs(output_dir, exist_ok=True)
    plt.savefig(f'{output_dir}/solution_quality_analysis.png', dpi=300, bbox_inches='tight')
    plt.savefig(f'{output_dir}/solution_quality_analysis.pdf', bbox_inches='tight')
    print(f"Saved solution quality plot to {output_dir}/solution_quality_analysis.png")
    plt.show()

def generate_summary_statistics(df, output_dir='results/plots'):
    """Generate summary statistics table"""
    
    print("\n" + "="*80)
    print("EXPERIMENT 1 SUMMARY STATISTICS")
    print("="*80)
    
    # Overall success rates by algorithm
    overall_stats = df.groupby('Algorithm').agg({
        'Success_Rate': ['mean', 'std', 'min', 'max', 'count'],
        'Runtime': ['mean', 'std'],
        'Cost_Per_Agent': ['mean', 'std']
    }).round(2)
    
    print("\nOverall Performance by Algorithm:")
    print(overall_stats.to_string())
    
    # Success rate by agent count
    agent_stats = df.groupby(['Algorithm', 'Agent_Count'])['Success_Rate'].mean().unstack()
    print(f"\nSuccess Rate (%) by Agent Count:")
    print(agent_stats.round(1).to_string())
    
    # Count of 100% success cases
    perfect_success = df[df['Success_Rate'] >= 99.9]
    perfect_counts = perfect_success.groupby('Algorithm').size()
    total_counts = df.groupby('Algorithm').size()
    perfect_percentage = (perfect_counts / total_counts * 100).round(1)
    
    print(f"\nPerfect Success Rate (100%) Frequency:")
    for alg in perfect_percentage.index:
        print(f"  {alg}: {perfect_counts.get(alg, 0)}/{total_counts[alg]} runs ({perfect_percentage[alg]}%)")
    
    # Save summary to file
    with open(f'{output_dir}/experiment1_summary.txt', 'w') as f:
        f.write("EXPERIMENT 1 SUMMARY STATISTICS\n")
        f.write("="*50 + "\n\n")
        f.write("Overall Performance by Algorithm:\n")
        f.write(overall_stats.to_string())
        f.write(f"\n\nSuccess Rate (%) by Agent Count:\n")
        f.write(agent_stats.round(1).to_string())
        f.write(f"\n\nPerfect Success Rate (100%) Frequency:\n")
        for alg in perfect_percentage.index:
            f.write(f"  {alg}: {perfect_counts.get(alg, 0)}/{total_counts[alg]} runs ({perfect_percentage[alg]}%)\n")
    
    print(f"\nSummary statistics saved to {output_dir}/experiment1_summary.txt")

def main():
    """Main function to generate all plots"""
    
    print("Generating Experiment 1 Analysis Plots")
    print("="*50)
    
    # Set style
    plt.style.use('default')
    sns.set_palette("husl")
    
    # Load data
    df = load_experiment_data()
    if df is None:
        return
    
    # Create output directory
    output_dir = 'results/plots'
    os.makedirs(output_dir, exist_ok=True)
    
    # Generate plots
    print("\n1. Generating success rate analysis plot...")
    plot_success_rates(df, output_dir)
    
    print("\n2. Generating success rate heatmaps...")
    plot_success_heatmaps(df, output_dir)
    
    print("\n3. Generating solution quality analysis plot...")
    plot_solution_quality(df, output_dir)
    
    print("\n4. Generating summary statistics...")
    generate_summary_statistics(df, output_dir)
    
    print(f"\nAll plots and analysis saved to {output_dir}/")
    print("Analysis complete!")

if __name__ == "__main__":
    main() 