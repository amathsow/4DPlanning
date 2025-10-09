#!/usr/bin/env python3
"""
Simplified Success Rate Analysis for Publication
Generates clean success rate plots without titles, with high DPI and proper algorithm names
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import seaborn as sns
from pathlib import Path
import argparse

# Set style for publication-quality plots
plt.rcParams.update({
    'font.size': 16,
    'font.family': 'serif',
    'axes.linewidth': 1.0,
    'axes.spines.right': False,
    'axes.spines.top': False,
    'grid.alpha': 0.3,
    'legend.frameon': False,
    'figure.dpi': 300,
    'savefig.dpi': 600,
    'savefig.bbox': 'tight'
})

def load_data(results_file):
    """Load and preprocess the experimental results"""
    try:
        df = pd.read_csv(results_file)
        print(f"Loaded {len(df)} experimental results")
        return df
    except FileNotFoundError:
        print(f"Error: Results file {results_file} not found")
        return None

def create_success_rate_plots(df, output_dir):
    """Create clean success rate line plots for publication"""
    
    # Calculate success rates for each configuration
    success_data = []
    for density in ['5pct', '10pct']:
        for agent_count in sorted(df['Agent_Count'].unique()):
            for algorithm in sorted(df['Algorithm'].unique()):
                subset = df[(df['Obstacle_Density'] == density) & 
                           (df['Agent_Count'] == agent_count) & 
                           (df['Algorithm'] == algorithm)]
                
                if len(subset) > 0:
                    success_rate = (subset['Success'].sum() / len(subset)) * 100
                    
                    success_data.append({
                        'Obstacle_Density': density,
                        'Agent_Count': agent_count,
                        'Algorithm': algorithm,
                        'Success_Rate': success_rate
                    })
    
    success_df = pd.DataFrame(success_data)
    
    # Create publication-ready figure
    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    
    densities = ['5pct', '10pct']
    
    # Updated algorithm names and distinct colors
    algorithm_names = {
        'CBS': 'CBS',
        'ECBS': 'ECBS', 
        'PP_WithPruning': 'PP',
        'DTAPP_IICR_WithPruning': 'DTAPP-IICR'
    }
    
    # Distinct, colorblind-friendly colors
    colors = {
        'CBS': '#1f77b4',      # Blue
        'ECBS': '#ff7f0e',     # Orange  
        'PP_WithPruning': '#2ca02c',        # Green
        'DTAPP_IICR_WithPruning': '#d62728' # Red
    }
    
    # Different markers for each algorithm
    markers = {
        'CBS': 'o',           # Circle
        'ECBS': 's',          # Square
        'PP_WithPruning': '^',           # Triangle up
        'DTAPP_IICR_WithPruning': 'D'    # Diamond
    }
    
    for i, density in enumerate(densities):
        ax = axes[i]
        density_data = success_df[success_df['Obstacle_Density'] == density]
        
        # Plot lines for each algorithm
        for algorithm in sorted(density_data['Algorithm'].unique()):
            alg_data = density_data[density_data['Algorithm'] == algorithm].sort_values('Agent_Count')
            
            if len(alg_data) > 0:
                display_name = algorithm_names.get(algorithm, algorithm)
                
                ax.plot(alg_data['Agent_Count'], alg_data['Success_Rate'], 
                       label=display_name,
                       marker=markers.get(algorithm, 'o'),
                       color=colors.get(algorithm, 'black'),
                       linewidth=3, 
                       markersize=8,
                       markerfacecolor='white',
                       markeredgewidth=2,
                       zorder=3)
        
        # Clean subplot formatting
        ax.set_xlabel('Number of Agents', fontsize=18, fontweight='bold')
        ax.set_ylabel('Success Rate (%)', fontsize=19, fontweight='bold')
        ax.set_ylim(0, 105)
        ax.grid(True, alpha=0.5, linestyle='-', linewidth=0.5)
        ax.tick_params(axis='both', which='major', labelsize=18)
        
        label = "a)" if i == 0 else "b)"
        ax.text(0.5, -0.25, label, transform=ax.transAxes,
                fontsize=22, fontweight='bold', ha='center', va='top')
        
        # Add obstacle density label in the middle of the graph
        # ax.text(0.5, 0.5, f'{density.replace("pct", "%")} Obstacles', 
        #         transform=ax.transAxes, ha='center', va='center',
        #         fontsize=14, fontweight='bold', 
        #         bbox=dict(boxstyle='round,pad=0.5', facecolor='white', alpha=0.8))
        
        # # Legend only on the right plot
        # if i == 1:
        #     ax.legend(loc='upper right', fontsize=12, 
        #              framealpha=0.9, fancybox=True, shadow=True)
    
    
    # Eliminar cualquier leyenda individual
    for ax in axes:
        if ax.get_legend() is not None:
            ax.legend_.remove()

    # Tomar los handles y labels del primer subplot (para evitar duplicados)
    handles, labels = axes[0].get_legend_handles_labels()

    # Crear leyenda global centrada arriba de la figura
    fig.legend(handles, labels,
            loc='upper center',
            bbox_to_anchor=(0.5, 1.09),
            ncol=len(labels),
            fontsize=18,
            frameon=True,
            fancybox=True,
            shadow=True)

    
    plt.tight_layout()
    
    # Save with high DPI
    plt.savefig(f"{output_dir}/success_rate_publication.png", dpi=600, bbox_inches='tight')
    plt.savefig(f"{output_dir}/success_rate_publication.pdf", bbox_inches='tight')
    print(f"Publication success rate plots saved to {output_dir}/success_rate_publication.png")
    plt.close()

def main():
    parser = argparse.ArgumentParser(description='Generate publication-ready success rate visualization')
    parser.add_argument('--results', default='scalability_results/scalability_results.csv',
                       help='Path to results CSV file')
    parser.add_argument('--output', default='scalability_results',
                       help='Output directory for plots')
    
    args = parser.parse_args()
    
    # Create output directory if it doesn't exist
    output_dir = Path(args.output)
    output_dir.mkdir(parents=True, exist_ok=True)
    
    # Load data
    df = load_data(args.results)
    if df is None:
        return
    
    print(f"Data shape: {df.shape}")
    print(f"Algorithms: {sorted(df['Algorithm'].unique())}")
    print(f"Agent counts: {sorted(df['Agent_Count'].unique())}")
    print(f"Obstacle densities: {sorted(df['Obstacle_Density'].unique())}")
    
    # Generate publication plot
    print("\nGenerating publication-ready success rate visualization...")
    create_success_rate_plots(df, output_dir)
    
    print(f"\nVisualization saved to: {output_dir}")
    print("Generated files:")
    print("  - success_rate_publication.png/pdf")

if __name__ == "__main__":
    main() 