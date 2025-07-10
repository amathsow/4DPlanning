#!/usr/bin/env python3
"""
Generate plots and tables for AAMAS conference submission
Analyzes results from 4D UAV traffic management experiments
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import seaborn as sns
from scipy import stats
import os
from pathlib import Path

# Set style for publication-quality plots
plt.style.use('seaborn-v0_8')
sns.set_palette("husl")

class ExperimentAnalyzer:
    def __init__(self, results_dir="run_experiments/results"):
        self.results_dir = Path(results_dir)
        self.output_dir = self.results_dir / "plots"
        self.output_dir.mkdir(exist_ok=True)
        
        # Load data
        self.load_data()
        
    def load_data(self):
        """Load experimental results from CSV files"""
        try:
            # Load results from both experiments with proper data types
            self.df_no_init = pd.read_csv(self.results_dir / "experiment1_results_no_init.csv", 
                                        dtype={'Obstacle_Density': str, 'Success_Rate': float})
            self.df_with_init = pd.read_csv(self.results_dir / "experiment1_results_with_init.csv",
                                          dtype={'Obstacle_Density': str, 'Success_Rate': float})
            
            # Add algorithm column
            self.df_no_init['Algorithm'] = 'PP Only'
            self.df_with_init['Algorithm'] = 'InitLNS + PP'
            
            # Combine datasets
            self.df = pd.concat([self.df_no_init, self.df_with_init], ignore_index=True)
            
        except FileNotFoundError:
            print("Warning: Could not find both result files. Looking for single file...")
            try:
                self.df = pd.read_csv(self.results_dir / "experiment1_results.csv")
                self.df['Algorithm'] = 'PP Only'  # Default assumption
            except FileNotFoundError:
                print("Error: No result files found!")
                return
        
        print(f"Loaded {len(self.df)} experimental results")
        
    def generate_scalability_plots(self):
        """Generate scalability analysis plots"""
        
        # 1. Success Rate vs Number of Agents
        plt.figure(figsize=(12, 8))
        
        for density in sorted(self.df['Obstacle_Density'].unique()):
            for alg in self.df['Algorithm'].unique():
                data = self.df[(self.df['Obstacle_Density'] == density) & 
                              (self.df['Algorithm'] == alg)]
                
                if len(data) == 0:
                    continue
                    
                # Group by agent count and calculate statistics
                grouped = data.groupby('Agent_Count')['Success_Rate'].agg(['mean', 'std']).reset_index()
                
                linestyle = '-' if alg == 'PP Only' else '--'
                plt.errorbar(grouped['Agent_Count'], grouped['mean'], 
                           yerr=grouped['std'], 
                           label=f'{density} obstacles ({alg})',
                           linestyle=linestyle, marker='o', capsize=5)
        
        plt.xlabel('Number of Agents')
        plt.ylabel('Success Rate (%)')
        plt.title('Scalability Analysis: Success Rate vs Number of Agents')
        plt.legend(bbox_to_anchor=(1.05, 1), loc='upper left')
        plt.grid(True, alpha=0.3)
        plt.tight_layout()
        plt.savefig(self.output_dir / 'scalability_success_rate.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        # 2. Runtime vs Number of Agents
        plt.figure(figsize=(12, 8))
        
        for density in sorted(self.df['Obstacle_Density'].unique()):
            for alg in self.df['Algorithm'].unique():
                data = self.df[(self.df['Obstacle_Density'] == density) & 
                              (self.df['Algorithm'] == alg)]
                
                if len(data) == 0:
                    continue
                    
                grouped = data.groupby('Agent_Count')['Runtime'].agg(['mean', 'std']).reset_index()
                
                linestyle = '-' if alg == 'PP Only' else '--'
                plt.errorbar(grouped['Agent_Count'], grouped['mean'], 
                           yerr=grouped['std'], 
                           label=f'{density} obstacles ({alg})',
                           linestyle=linestyle, marker='s', capsize=5)
        
        plt.xlabel('Number of Agents')
        plt.ylabel('Runtime (seconds)')
        plt.title('Scalability Analysis: Runtime vs Number of Agents')
        plt.legend(bbox_to_anchor=(1.05, 1), loc='upper left')
        plt.grid(True, alpha=0.3)
        plt.tight_layout()
        plt.savefig(self.output_dir / 'scalability_runtime.png', dpi=300, bbox_inches='tight')
        plt.close()
        
    def generate_obstacle_impact_plots(self):
        """Generate obstacle density impact analysis"""
        
        # Success Rate vs Obstacle Density
        fig, axes = plt.subplots(2, 2, figsize=(15, 12))
        
        agent_counts = sorted(self.df['Agent_Count'].unique())
        selected_agents = agent_counts[::2]  # Select every other agent count
        
        for i, agents in enumerate(selected_agents[:4]):
            ax = axes[i//2, i%2]
            
            for alg in self.df['Algorithm'].unique():
                data = self.df[(self.df['Agent_Count'] == agents) & 
                              (self.df['Algorithm'] == alg)]
                
                if len(data) == 0:
                    continue
                    
                grouped = data.groupby('Obstacle_Density')['Success_Rate'].agg(['mean', 'std']).reset_index()
                
                ax.errorbar(range(len(grouped)), grouped['mean'], 
                          yerr=grouped['std'], 
                          label=alg, marker='o', capsize=5)
            
            ax.set_xlabel('Obstacle Density')
            ax.set_ylabel('Success Rate (%)')
            ax.set_title(f'{agents} Agents')
            ax.set_xticks(range(len(grouped)))
            ax.set_xticklabels(grouped['Obstacle_Density'])
            ax.legend()
            ax.grid(True, alpha=0.3)
        
        plt.suptitle('Impact of Obstacle Density on Success Rate')
        plt.tight_layout()
        plt.savefig(self.output_dir / 'obstacle_impact.png', dpi=300, bbox_inches='tight')
        plt.close()
        
    def generate_heatmaps(self):
        """Generate heatmaps for success rate and runtime"""
        
        for alg in self.df['Algorithm'].unique():
            data = self.df[self.df['Algorithm'] == alg]
            
            # Success Rate Heatmap
            pivot_success = data.groupby(['Obstacle_Density', 'Agent_Count'])['Success_Rate'].mean().unstack()
            
            plt.figure(figsize=(10, 6))
            sns.heatmap(pivot_success, annot=True, fmt='.1f', cmap='RdYlGn', 
                       cbar_kws={'label': 'Success Rate (%)'})
            plt.title(f'Success Rate Heatmap - {alg}')
            plt.xlabel('Number of Agents')
            plt.ylabel('Obstacle Density')
            plt.tight_layout()
            plt.savefig(self.output_dir / f'heatmap_success_{alg.replace(" ", "_")}.png', 
                       dpi=300, bbox_inches='tight')
            plt.close()
            
            # Runtime Heatmap
            pivot_runtime = data.groupby(['Obstacle_Density', 'Agent_Count'])['Runtime'].mean().unstack()
            
            plt.figure(figsize=(10, 6))
            sns.heatmap(pivot_runtime, annot=True, fmt='.1f', cmap='YlOrRd', 
                       cbar_kws={'label': 'Runtime (seconds)'})
            plt.title(f'Runtime Heatmap - {alg}')
            plt.xlabel('Number of Agents')
            plt.ylabel('Obstacle Density')
            plt.tight_layout()
            plt.savefig(self.output_dir / f'heatmap_runtime_{alg.replace(" ", "_")}.png', 
                       dpi=300, bbox_inches='tight')
            plt.close()
            
    def generate_comparison_plots(self):
        """Generate algorithm comparison plots"""
        
        if len(self.df['Algorithm'].unique()) < 2:
            print("Skipping comparison plots - only one algorithm found")
            return
            
        # Success Rate Comparison
        plt.figure(figsize=(12, 8))
        
        # Create grouped bar chart
        agent_counts = sorted(self.df['Agent_Count'].unique())
        x = np.arange(len(agent_counts))
        width = 0.35
        
        algorithms = sorted(self.df['Algorithm'].unique())
        
        for i, alg in enumerate(algorithms):
            success_rates = []
            errors = []
            
            for agents in agent_counts:
                data = self.df[(self.df['Agent_Count'] == agents) & 
                              (self.df['Algorithm'] == alg)]
                if len(data) > 0:
                    success_rates.append(data['Success_Rate'].mean())
                    errors.append(data['Success_Rate'].std())
                else:
                    success_rates.append(0)
                    errors.append(0)
            
            plt.bar(x + i*width, success_rates, width, 
                   label=alg, yerr=errors, capsize=5)
        
        plt.xlabel('Number of Agents')
        plt.ylabel('Success Rate (%)')
        plt.title('Algorithm Comparison: Success Rate')
        plt.xticks(x + width/2, agent_counts)
        plt.legend()
        plt.grid(True, alpha=0.3)
        plt.tight_layout()
        plt.savefig(self.output_dir / 'algorithm_comparison_success.png', dpi=300, bbox_inches='tight')
        plt.close()
        
    def generate_statistical_analysis(self):
        """Generate statistical analysis tables"""
        
        # Performance Summary Table
        summary_data = []
        
        for density in sorted(self.df['Obstacle_Density'].unique()):
            for agents in sorted(self.df['Agent_Count'].unique()):
                row = {'Obstacle_Density': density, 'Agent_Count': agents}
                
                for alg in self.df['Algorithm'].unique():
                    data = self.df[(self.df['Obstacle_Density'] == density) & 
                                  (self.df['Agent_Count'] == agents) & 
                                  (self.df['Algorithm'] == alg)]
                    
                    if len(data) > 0:
                        row[f'{alg}_Success_Mean'] = data['Success_Rate'].mean()
                        row[f'{alg}_Success_Std'] = data['Success_Rate'].std()
                        row[f'{alg}_Runtime_Mean'] = data['Runtime'].mean()
                        row[f'{alg}_Runtime_Std'] = data['Runtime'].std()
                    else:
                        row[f'{alg}_Success_Mean'] = 0
                        row[f'{alg}_Success_Std'] = 0
                        row[f'{alg}_Runtime_Mean'] = 0
                        row[f'{alg}_Runtime_Std'] = 0
                
                summary_data.append(row)
        
        summary_df = pd.DataFrame(summary_data)
        summary_df.to_csv(self.output_dir / 'performance_summary.csv', index=False)
        
        # Statistical Significance Tests
        if len(self.df['Algorithm'].unique()) >= 2:
            algorithms = sorted(self.df['Algorithm'].unique())
            significance_data = []
            
            for density in sorted(self.df['Obstacle_Density'].unique()):
                for agents in sorted(self.df['Agent_Count'].unique()):
                    data1 = self.df[(self.df['Obstacle_Density'] == density) & 
                                   (self.df['Agent_Count'] == agents) & 
                                   (self.df['Algorithm'] == algorithms[0])]
                    data2 = self.df[(self.df['Obstacle_Density'] == density) & 
                                   (self.df['Agent_Count'] == agents) & 
                                   (self.df['Algorithm'] == algorithms[1])]
                    
                    if len(data1) > 0 and len(data2) > 0:
                        # Mann-Whitney U test
                        statistic, p_value = stats.mannwhitneyu(
                            data1['Success_Rate'], data2['Success_Rate'], 
                            alternative='two-sided'
                        )
                        
                        # Effect size (Cohen's d)
                        pooled_std = np.sqrt(((len(data1)-1)*data1['Success_Rate'].var() + 
                                            (len(data2)-1)*data2['Success_Rate'].var()) / 
                                           (len(data1)+len(data2)-2))
                        cohens_d = (data2['Success_Rate'].mean() - data1['Success_Rate'].mean()) / pooled_std
                        
                        significance_data.append({
                            'Obstacle_Density': density,
                            'Agent_Count': agents,
                            'Mann_Whitney_U': statistic,
                            'P_Value': p_value,
                            'Cohens_D': cohens_d,
                            'Significant': p_value < 0.05
                        })
            
            significance_df = pd.DataFrame(significance_data)
            significance_df.to_csv(self.output_dir / 'statistical_significance.csv', index=False)
        
    def generate_latex_tables(self):
        """Generate LaTeX tables for paper"""
        
        # Main results table
        latex_table = "\\begin{table}[htbp]\n"
        latex_table += "\\centering\n"
        latex_table += "\\caption{Performance Comparison Results}\n"
        latex_table += "\\label{tab:results}\n"
        latex_table += "\\begin{tabular}{|c|c|c|c|c|c|}\n"
        latex_table += "\\hline\n"
        latex_table += "Obstacle & Agents & \\multicolumn{2}{c|}{PP Only} & \\multicolumn{2}{c|}{InitLNS + PP} \\\\\n"
        latex_table += "Density & & Success\\% & Runtime(s) & Success\\% & Runtime(s) \\\\\n"
        latex_table += "\\hline\n"
        
        for density in sorted(self.df['Obstacle_Density'].unique()):
            for agents in sorted(self.df['Agent_Count'].unique()):
                latex_table += f"{density} & {agents} & "
                
                for alg in sorted(self.df['Algorithm'].unique()):
                    data = self.df[(self.df['Obstacle_Density'] == density) & 
                                  (self.df['Agent_Count'] == agents) & 
                                  (self.df['Algorithm'] == alg)]
                    
                    if len(data) > 0:
                        success_mean = data['Success_Rate'].mean()
                        success_std = data['Success_Rate'].std()
                        runtime_mean = data['Runtime'].mean()
                        runtime_std = data['Runtime'].std()
                        
                        latex_table += f"{success_mean:.1f}$\\pm${success_std:.1f} & "
                        latex_table += f"{runtime_mean:.1f}$\\pm${runtime_std:.1f}"
                    else:
                        latex_table += "-- & --"
                    
                    if alg != sorted(self.df['Algorithm'].unique())[-1]:
                        latex_table += " & "
                
                latex_table += " \\\\\n"
        
        latex_table += "\\hline\n"
        latex_table += "\\end{tabular}\n"
        latex_table += "\\end{table}\n"
        
        with open(self.output_dir / 'results_table.tex', 'w') as f:
            f.write(latex_table)
        
    def generate_all_plots(self):
        """Generate all plots and tables"""
        print("Generating scalability plots...")
        self.generate_scalability_plots()
        
        print("Generating obstacle impact plots...")
        self.generate_obstacle_impact_plots()
        
        print("Generating heatmaps...")
        self.generate_heatmaps()
        
        print("Generating comparison plots...")
        self.generate_comparison_plots()
        
        print("Generating statistical analysis...")
        self.generate_statistical_analysis()
        
        print("Generating LaTeX tables...")
        self.generate_latex_tables()
        
        print(f"All plots and tables saved to: {self.output_dir}")

def main():
    analyzer = ExperimentAnalyzer()
    analyzer.generate_all_plots()

if __name__ == "__main__":
    main() 