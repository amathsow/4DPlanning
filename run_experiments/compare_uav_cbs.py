#!/usr/bin/env python3
"""
Comparison script for UAV-CBS vs LNS algorithms
Based on Ho et al. (2019) "Multi-Agent Path Finding for UAV Traffic Management"
"""

import subprocess
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import seaborn as sns
import os
import time
from pathlib import Path

def run_experiment(algorithm, map_file, scenario_file, num_agents, time_limit, output_prefix, **kwargs):
    """Run a single experiment with specified algorithm"""
    
    cmd = [
        "./preflight_plan",
        "-m", map_file,
        "-a", scenario_file,
        "-k", str(num_agents),
        "-t", str(time_limit),
        "-o", output_prefix,
        "--solver", algorithm,
        "--screen", "1"
    ]
    
    # Add algorithm-specific parameters
    for key, value in kwargs.items():
        if key.startswith("--"):
            cmd.extend([key, str(value)])
        else:
            cmd.extend([f"--{key}", str(value)])
    
    print(f"Running: {' '.join(cmd)}")
    
    start_time = time.time()
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=time_limit + 30)
        runtime = time.time() - start_time
        
        return {
            'algorithm': algorithm,
            'num_agents': num_agents,
            'success': result.returncode == 0,
            'runtime': runtime,
            'stdout': result.stdout,
            'stderr': result.stderr
        }
    except subprocess.TimeoutExpired:
        return {
            'algorithm': algorithm,
            'num_agents': num_agents,
            'success': False,
            'runtime': time_limit,
            'stdout': '',
            'stderr': 'Timeout'
        }

def parse_results(result, csv_file):
    """Parse results from CSV file if available"""
    if not result['success']:
        return result
    
    try:
        if os.path.exists(csv_file):
            df = pd.read_csv(csv_file)
            if len(df) > 0:
                last_row = df.iloc[-1]
                result.update({
                    'solution_cost': last_row.get('solution cost', 0),
                    'nodes_expanded': last_row.get('LL expanded nodes', 0),
                    'preprocessing_time': last_row.get('preprocessing runtime', 0),
                    'success_rate': last_row.get('success', 1.0)
                })
    except Exception as e:
        print(f"Error parsing CSV {csv_file}: {e}")
    
    return result

def run_comparison_experiments():
    """Run comprehensive comparison between UAV-CBS and LNS"""
    
    # Experiment configurations
    scenarios = [
        {
            'name': 'UAV_Small',
            'map': 'uav_scenarios/environment.3dmap',
            'scenario': 'uav_scenarios/scenario_0.3dscen',
            'agents': [10, 20, 30, 40, 50]
        },
        {
            'name': 'UAV_Medium',
            'map': 'uav_scenarios/LinkopingSmall3DMap.3dmap',
            'scenario': 'uav_scenarios/LinkopingSmallScenario_1.3dscen',
            'agents': [10, 20, 30, 40, 50]
        },
        {
            'name': 'Obstacles_5pct',
            'map': 'experiment1/obstacles_5pct/environment.3dmap',
            'scenario': 'experiment1/obstacles_5pct/scenario_0.3dscen',
            'agents': [10, 20, 30, 40, 50]
        }
    ]
    
    algorithms = [
        {
            'name': 'LNS',
            'solver': 'LNS',
            'params': {
                'initLNS': 'true',
                'enablePruning': 'true',
                'roundTrip': 'true',
                'deliveryWaitTime': '10'
            }
        },
        {
            'name': 'UAV-CBS',
            'solver': 'UAV-CBS',
            'params': {
                'roundTrip': 'true',
                'deliveryWaitTime': '10'
            }
        }
    ]
    
    results = []
    time_limit = 60  # 60 seconds per run
    
    print("Starting UAV-CBS vs LNS comparison experiments...")
    print("=" * 60)
    
    for scenario in scenarios:
        print(f"\nTesting scenario: {scenario['name']}")
        
        for num_agents in scenario['agents']:
            print(f"  Agents: {num_agents}")
            
            for algorithm in algorithms:
                print(f"    Algorithm: {algorithm['name']}")
                
                output_prefix = f"comparison_{scenario['name']}_{num_agents}_{algorithm['name']}"
                
                result = run_experiment(
                    algorithm['solver'],
                    scenario['map'],
                    scenario['scenario'],
                    num_agents,
                    time_limit,
                    output_prefix,
                    **algorithm['params']
                )
                
                # Parse additional results from CSV
                csv_file = f"{output_prefix}-{algorithm['solver']}.csv"
                result = parse_results(result, csv_file)
                
                result.update({
                    'scenario': scenario['name'],
                    'algorithm_name': algorithm['name']
                })
                
                results.append(result)
                
                print(f"      Success: {result['success']}, Runtime: {result['runtime']:.2f}s")
                
                # Clean up temporary files
                for ext in ['.csv', '-UAV-CBS.csv', '-LNS.csv', '-initLNS.csv']:
                    temp_file = output_prefix + ext
                    if os.path.exists(temp_file):
                        os.remove(temp_file)
    
    return results

def analyze_results(results):
    """Analyze and visualize comparison results"""
    
    df = pd.DataFrame(results)
    
    # Save raw results
    df.to_csv('results/uav_cbs_comparison.csv', index=False)
    
    print("\n" + "=" * 60)
    print("ANALYSIS RESULTS")
    print("=" * 60)
    
    # Success rate analysis
    success_rate = df.groupby(['algorithm_name', 'scenario']).agg({
        'success': 'mean',
        'num_agents': 'count'
    }).reset_index()
    success_rate.columns = ['Algorithm', 'Scenario', 'Success_Rate', 'Count']
    
    print("\nSUCCESS RATES:")
    print(success_rate.to_string(index=False))
    
    # Runtime analysis (only successful runs)
    successful_df = df[df['success'] == True]
    if len(successful_df) > 0:
        runtime_stats = successful_df.groupby(['algorithm_name', 'scenario']).agg({
            'runtime': ['mean', 'std', 'min', 'max'],
            'num_agents': 'mean'
        }).reset_index()
        
        print("\nRUNTIME STATISTICS (successful runs only):")
        print(runtime_stats.to_string(index=False))
        
        # Cost analysis (if available)
        if 'solution_cost' in successful_df.columns:
            cost_stats = successful_df.groupby(['algorithm_name', 'scenario']).agg({
                'solution_cost': ['mean', 'std', 'min', 'max'],
                'num_agents': 'mean'
            }).reset_index()
            
            print("\nSOLUTION COST STATISTICS:")
            print(cost_stats.to_string(index=False))
    
    # Generate plots
    generate_comparison_plots(df)
    
    return df

def generate_comparison_plots(df):
    """Generate comparison plots"""
    
    plt.style.use('default')
    fig, axes = plt.subplots(2, 2, figsize=(15, 12))
    
    # 1. Success Rate by Number of Agents
    success_pivot = df.pivot_table(
        values='success', 
        index='num_agents', 
        columns='algorithm_name', 
        aggfunc='mean'
    )
    
    success_pivot.plot(kind='line', marker='o', ax=axes[0,0])
    axes[0,0].set_title('Success Rate vs Number of Agents')
    axes[0,0].set_xlabel('Number of Agents')
    axes[0,0].set_ylabel('Success Rate')
    axes[0,0].legend()
    axes[0,0].grid(True, alpha=0.3)
    
    # 2. Runtime by Number of Agents (successful runs only)
    successful_df = df[df['success'] == True]
    if len(successful_df) > 0:
        runtime_pivot = successful_df.pivot_table(
            values='runtime',
            index='num_agents',
            columns='algorithm_name',
            aggfunc='mean'
        )
        
        runtime_pivot.plot(kind='line', marker='s', ax=axes[0,1])
        axes[0,1].set_title('Average Runtime vs Number of Agents')
        axes[0,1].set_xlabel('Number of Agents')
        axes[0,1].set_ylabel('Runtime (seconds)')
        axes[0,1].legend()
        axes[0,1].grid(True, alpha=0.3)
    
    # 3. Success Rate Heatmap by Scenario
    success_heatmap = df.pivot_table(
        values='success',
        index='scenario',
        columns='algorithm_name',
        aggfunc='mean'
    )
    
    sns.heatmap(success_heatmap, annot=True, cmap='RdYlGn', ax=axes[1,0])
    axes[1,0].set_title('Success Rate by Scenario')
    axes[1,0].set_xlabel('Algorithm')
    axes[1,0].set_ylabel('Scenario')
    
    # 4. Runtime Distribution
    if len(successful_df) > 0:
        successful_df.boxplot(column='runtime', by='algorithm_name', ax=axes[1,1])
        axes[1,1].set_title('Runtime Distribution (Successful Runs)')
        axes[1,1].set_xlabel('Algorithm')
        axes[1,1].set_ylabel('Runtime (seconds)')
        plt.suptitle('')  # Remove default title
    
    plt.tight_layout()
    plt.savefig('results/uav_cbs_comparison_plots.png', dpi=300, bbox_inches='tight')
    plt.show()
    
    print(f"\nPlots saved to: results/uav_cbs_comparison_plots.png")

def main():
    """Main function"""
    
    # Create results directory
    os.makedirs('results', exist_ok=True)
    
    # Change to project root directory
    os.chdir('..')
    
    # Build the project
    print("Building project...")
    subprocess.run(['make'], check=True)
    
    # Run experiments
    results = run_comparison_experiments()
    
    # Analyze results
    df = analyze_results(results)
    
    print("\n" + "=" * 60)
    print("COMPARISON COMPLETE!")
    print("=" * 60)
    print(f"Total experiments: {len(results)}")
    print(f"Results saved to: results/uav_cbs_comparison.csv")
    print("Key findings:")
    
    # Summary statistics
    success_by_algo = df.groupby('algorithm_name')['success'].mean()
    runtime_by_algo = df[df['success']].groupby('algorithm_name')['runtime'].mean()
    
    for algo in success_by_algo.index:
        print(f"  {algo}:")
        print(f"    Success Rate: {success_by_algo[algo]:.1%}")
        if algo in runtime_by_algo.index:
            print(f"    Avg Runtime: {runtime_by_algo[algo]:.2f}s")

if __name__ == "__main__":
    main() 