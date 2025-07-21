#!/usr/bin/env python3
"""
Experiment 1 Results Analysis and Visualization
Generates tables showing success rate and runtime by obstacle density and number of agents
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import seaborn as sns
from pathlib import Path
import sys

def load_results(results_file):
    """Load and clean the experimental results"""
    try:
        df = pd.read_csv(results_file)
        print(f"Loaded {len(df)} experimental runs")
        
        # Clean data types
        df['Success'] = df['Success'].astype(bool)
        df['Runtime'] = pd.to_numeric(df['Runtime'], errors='coerce')
        df['Cost'] = pd.to_numeric(df['Cost'], errors='coerce')
        df['Instance_Success_Rate'] = pd.to_numeric(df['Instance_Success_Rate'], errors='coerce')
        
        # Fill NaN values
        df['Runtime'] = df['Runtime'].fillna(300.0)  # Max time limit
        df['Cost'] = df['Cost'].fillna(0.0)
        df['Instance_Success_Rate'] = df['Instance_Success_Rate'].fillna(0.0)
        
        return df
    except FileNotFoundError:
        print(f"Results file not found: {results_file}")
        return None

def create_success_rate_table(df):
    """Create success rate table by obstacle density and agent count"""
    print("\n" + "="*80)
    print("SUCCESS RATE TABLE (% of instances solved)")
    print("="*80)
    
    # Calculate success rate by algorithm, obstacle density, and agent count
    success_table = df.groupby(['Algorithm', 'Obstacle_Density', 'Agent_Count'])['Success'].agg(['count', 'sum']).reset_index()
    success_table['Success_Rate'] = (success_table['sum'] / success_table['count'] * 100).round(1)
    
    # Pivot table for better visualization
    pivot_success = success_table.pivot_table(
        index=['Algorithm', 'Obstacle_Density'], 
        columns='Agent_Count', 
        values='Success_Rate', 
        fill_value=0
    )
    
    print(pivot_success.to_string())
    
    # Create individual algorithm tables
    algorithms = df['Algorithm'].unique()
    for algo in algorithms:
        print(f"\n{'-'*60}")
        print(f"SUCCESS RATE for {algo} (%)")
        print(f"{'-'*60}")
        
        algo_data = success_table[success_table['Algorithm'] == algo]
        algo_pivot = algo_data.pivot_table(
            index='Obstacle_Density', 
            columns='Agent_Count', 
            values='Success_Rate', 
            fill_value=0
        )
        print(algo_pivot.to_string())
    
    return pivot_success

def create_runtime_table(df):
    """Create runtime table by obstacle density and agent count (successful runs only)"""
    print("\n" + "="*80)
    print("AVERAGE RUNTIME TABLE (seconds, successful runs only)")
    print("="*80)
    
    # Filter only successful runs
    successful_runs = df[df['Success'] == True]
    
    if len(successful_runs) == 0:
        print("No successful runs found!")
        return None
    
    # Calculate average runtime by algorithm, obstacle density, and agent count
    runtime_table = successful_runs.groupby(['Algorithm', 'Obstacle_Density', 'Agent_Count'])['Runtime'].agg(['mean', 'count']).reset_index()
    runtime_table['Avg_Runtime'] = runtime_table['mean'].round(2)
    
    # Pivot table for better visualization
    pivot_runtime = runtime_table.pivot_table(
        index=['Algorithm', 'Obstacle_Density'], 
        columns='Agent_Count', 
        values='Avg_Runtime', 
        fill_value=np.nan
    )
    
    print(pivot_runtime.to_string())
    
    # Create individual algorithm tables
    algorithms = successful_runs['Algorithm'].unique()
    for algo in algorithms:
        print(f"\n{'-'*60}")
        print(f"AVERAGE RUNTIME for {algo} (seconds)")
        print(f"{'-'*60}")
        
        algo_data = runtime_table[runtime_table['Algorithm'] == algo]
        if len(algo_data) > 0:
            algo_pivot = algo_data.pivot_table(
                index='Obstacle_Density', 
                columns='Agent_Count', 
                values='Avg_Runtime', 
                fill_value=np.nan
            )
            print(algo_pivot.to_string())
        else:
            print(f"No successful runs for {algo}")
    
    return pivot_runtime

def create_combined_table(df):
    """Create combined table showing both success rate and runtime"""
    print("\n" + "="*80)
    print("COMBINED TABLE: Success Rate (%) / Runtime (s)")
    print("="*80)
    
    # Calculate success rate
    success_stats = df.groupby(['Algorithm', 'Obstacle_Density', 'Agent_Count']).agg({
        'Success': ['count', 'sum']
    }).reset_index()
    success_stats.columns = ['Algorithm', 'Obstacle_Density', 'Agent_Count', 'Total_Runs', 'Successful_Runs']
    success_stats['Success_Rate'] = (success_stats['Successful_Runs'] / success_stats['Total_Runs'] * 100).round(1)
    
    # Calculate average runtime for successful runs
    successful_runs = df[df['Success'] == True]
    runtime_stats = successful_runs.groupby(['Algorithm', 'Obstacle_Density', 'Agent_Count'])['Runtime'].mean().reset_index()
    runtime_stats['Avg_Runtime'] = runtime_stats['Runtime'].round(2)
    
    # Merge success and runtime data
    combined = success_stats.merge(
        runtime_stats[['Algorithm', 'Obstacle_Density', 'Agent_Count', 'Avg_Runtime']], 
        on=['Algorithm', 'Obstacle_Density', 'Agent_Count'], 
        how='left'
    )
    
    # Create combined string: "success_rate% / runtime_s"
    combined['Combined'] = combined.apply(lambda row: 
        f"{row['Success_Rate']:.1f}% / {row['Avg_Runtime']:.2f}s" if pd.notna(row['Avg_Runtime']) 
        else f"{row['Success_Rate']:.1f}% / --", axis=1)
    
    # Create pivot table
    pivot_combined = combined.pivot_table(
        index=['Algorithm', 'Obstacle_Density'], 
        columns='Agent_Count', 
        values='Combined', 
        fill_value="0.0% / --",
        aggfunc='first'
    )
    
    print(pivot_combined.to_string())
    
    return pivot_combined

def create_visualizations(df, output_dir):
    """Create visualization plots"""
    plt.style.use('default')
    fig_size = (15, 10)
    
    # Set up the plotting directory
    plot_dir = Path(output_dir) / "plots"
    plot_dir.mkdir(exist_ok=True)
    
    # 1. Success Rate Heatmap
    print(f"\nGenerating success rate heatmap...")
    
    success_data = df.groupby(['Algorithm', 'Obstacle_Density', 'Agent_Count'])['Success'].mean().reset_index()
    success_data['Success_Rate'] = success_data['Success'] * 100
    
    fig, axes = plt.subplots(2, 2, figsize=fig_size)
    fig.suptitle('Success Rate by Algorithm (%)', fontsize=16, fontweight='bold')
    
    algorithms = df['Algorithm'].unique()
    for i, algo in enumerate(algorithms):
        row, col = i // 2, i % 2
        algo_data = success_data[success_data['Algorithm'] == algo]
        
        if len(algo_data) > 0:
            pivot_data = algo_data.pivot_table(
                index='Obstacle_Density', 
                columns='Agent_Count', 
                values='Success_Rate', 
                fill_value=0
            )
            
            sns.heatmap(pivot_data, annot=True, fmt='.1f', cmap='RdYlGn', 
                       vmin=0, vmax=100, ax=axes[row, col])
            axes[row, col].set_title(f'{algo}')
            axes[row, col].set_xlabel('Number of Agents')
            axes[row, col].set_ylabel('Obstacle Density')
        else:
            axes[row, col].text(0.5, 0.5, f'No data for {algo}', 
                               ha='center', va='center', transform=axes[row, col].transAxes)
            axes[row, col].set_title(f'{algo}')
    
    plt.tight_layout()
    plt.savefig(plot_dir / "success_rate_heatmap.png", dpi=300, bbox_inches='tight')
    plt.close()
    
    # 2. Runtime Comparison (successful runs only)
    print(f"Generating runtime comparison plot...")
    
    successful_runs = df[df['Success'] == True]
    if len(successful_runs) > 0:
        fig, ax = plt.subplots(figsize=(12, 8))
        
        # Box plot of runtime by algorithm
        sns.boxplot(data=successful_runs, x='Algorithm', y='Runtime', ax=ax)
        ax.set_title('Runtime Distribution by Algorithm (Successful Runs Only)', fontsize=14, fontweight='bold')
        ax.set_xlabel('Algorithm')
        ax.set_ylabel('Runtime (seconds)')
        plt.xticks(rotation=45)
        
        plt.tight_layout()
        plt.savefig(plot_dir / "runtime_comparison.png", dpi=300, bbox_inches='tight')
        plt.close()
    
    # 3. Success Rate vs Agent Count
    print(f"Generating success rate vs agent count plot...")
    
    fig, ax = plt.subplots(figsize=(12, 8))
    
    for algo in algorithms:
        algo_data = success_data[success_data['Algorithm'] == algo]
        if len(algo_data) > 0:
            # Average across obstacle densities
            avg_by_agents = algo_data.groupby('Agent_Count')['Success_Rate'].mean()
            ax.plot(avg_by_agents.index, avg_by_agents.values, marker='o', label=algo, linewidth=2)
    
    ax.set_title('Success Rate vs Number of Agents (Average across obstacle densities)', fontsize=14, fontweight='bold')
    ax.set_xlabel('Number of Agents')
    ax.set_ylabel('Success Rate (%)')
    ax.legend()
    ax.grid(True, alpha=0.3)
    ax.set_ylim(0, 105)
    
    plt.tight_layout()
    plt.savefig(plot_dir / "success_vs_agents.png", dpi=300, bbox_inches='tight')
    plt.close()
    
    print(f"Plots saved to: {plot_dir}")

def generate_summary_report(df, output_dir):
    """Generate a comprehensive summary report"""
    report_file = Path(output_dir) / "experiment1_summary_report.txt"
    
    with open(report_file, 'w') as f:
        f.write("="*80 + "\n")
        f.write("EXPERIMENT 1: ALGORITHM COMPARISON SUMMARY REPORT\n")
        f.write("="*80 + "\n")
        f.write(f"Generated: {pd.Timestamp.now()}\n")
        f.write(f"Total runs: {len(df)}\n")
        f.write(f"Algorithms tested: {', '.join(df['Algorithm'].unique())}\n")
        f.write(f"Obstacle densities: {', '.join(df['Obstacle_Density'].unique())}\n")
        f.write(f"Agent counts: {', '.join(map(str, sorted(df['Agent_Count'].unique())))}\n")
        f.write("\n")
        
        # Overall statistics
        f.write("OVERALL STATISTICS\n")
        f.write("-"*50 + "\n")
        overall_stats = df.groupby('Algorithm').agg({
            'Success': ['count', 'sum', 'mean'],
            'Runtime': 'mean'
        }).round(3)
        overall_stats.columns = ['Total_Runs', 'Successful_Runs', 'Success_Rate', 'Avg_Runtime']
        overall_stats['Success_Rate'] = (overall_stats['Success_Rate'] * 100).round(1)
        f.write(overall_stats.to_string())
        f.write("\n\n")
        
        # Best and worst performing scenarios
        f.write("BEST PERFORMING SCENARIOS (by success rate)\n")
        f.write("-"*50 + "\n")
        scenario_stats = df.groupby(['Algorithm', 'Obstacle_Density', 'Agent_Count'])['Success'].mean().reset_index()
        scenario_stats['Success_Rate'] = (scenario_stats['Success'] * 100).round(1)
        best_scenarios = scenario_stats.nlargest(10, 'Success_Rate')
        f.write(best_scenarios.to_string(index=False))
        f.write("\n\n")
        
        f.write("WORST PERFORMING SCENARIOS (by success rate)\n")
        f.write("-"*50 + "\n")
        worst_scenarios = scenario_stats.nsmallest(10, 'Success_Rate')
        f.write(worst_scenarios.to_string(index=False))
        f.write("\n\n")
    
    print(f"Summary report saved to: {report_file}")

def main():
    """Main function"""
    # Default file paths
    results_file = "run_experiments/results/enhanced_experiment1_results.csv"
    output_dir = "run_experiments/results"
    
    # Check if custom file path provided
    if len(sys.argv) > 1:
        results_file = sys.argv[1]
    if len(sys.argv) > 2:
        output_dir = sys.argv[2]
    
    print(f"Loading results from: {results_file}")
    print(f"Output directory: {output_dir}")
    
    # Load data
    df = load_results(results_file)
    if df is None:
        return
    
    # Create output directory
    Path(output_dir).mkdir(parents=True, exist_ok=True)
    
    # Generate tables and analysis
    success_table = create_success_rate_table(df)
    runtime_table = create_runtime_table(df)
    combined_table = create_combined_table(df)
    
    # Create visualizations
    create_visualizations(df, output_dir)
    
    # Generate summary report
    generate_summary_report(df, output_dir)
    
    print(f"\n" + "="*80)
    print("ANALYSIS COMPLETE!")
    print(f"Results saved to: {output_dir}")
    print("="*80)

if __name__ == "__main__":
    main() 