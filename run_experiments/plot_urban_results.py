#!/usr/bin/env python3

import pandas as pd
import numpy as np
from pathlib import Path

def load_results():
    """Load experiment results from CSV."""
    df = pd.read_csv('urban_results/urban_experiment_results.csv')
    print(f"Loaded {len(df)} results from urban_results/urban_experiment_results.csv")
    print(f"Columns: {df.columns.tolist()}")
    print(f"Algorithms: {df['Algorithm'].unique()}")
    print(f"NFZ counts: {sorted(df['NFZ_Count'].unique())}")
    print(f"Agent counts: {sorted(df['Agent_Count'].unique())}")
    return df

def create_summary_table(df):
    """Create summary table with success rate and runtime with standard deviation."""
    
    # Algorithm labels for display
    algo_labels = {
        'DTAPP_IICR': 'DTAPP-IICR',
        'DTAPP_IICR_WO': 'DTAPP-IICR (W/O)',
        'PP': 'PP',
        'PP_WO': 'PP (W/O)'
    }
    
    # Create main results table
    table_data = []
    
    for _, row in df.iterrows():
        # Format runtime as mean ± standard deviation
        n_instances = row['Total_Instances']
        mean_runtime = row['Avg_Runtime']
        std_runtime = row['Std_Runtime']
        
        if n_instances > 1 and std_runtime > 0:
            # Show mean ± standard deviation
            runtime_str = f"{mean_runtime:.1f} ± {std_runtime:.1f}"
        else:
            # If only 1 instance or no variance, just show mean
            runtime_str = f"{mean_runtime:.1f}"
        
        table_data.append({
            'Algorithm': algo_labels.get(row['Algorithm'], row['Algorithm']),
            'NFZ Count': row['NFZ_Count'],
            'Agents': row['Agent_Count'],
            'Success Rate (%)': f"{row['Success_Rate']:.1f}",
            'Runtime (s)': runtime_str
        })
    
    main_table_df = pd.DataFrame(table_data)
    
    # Save main table
    main_table_df.to_csv('urban_results/summary_table.csv', index=False)
    print("Summary table saved to urban_results/summary_table.csv")
    
    # Print main table
    print("\n" + "="*80)
    print("URBAN EXPERIMENT SUMMARY TABLE")
    print("="*80)
    print(main_table_df.to_string(index=False))
    print("="*80)
    
    return main_table_df

def main():
    """Main function to generate summary table."""
    
    # Create output directory
    Path('urban_results').mkdir(exist_ok=True)
    
    # Load results
    df = load_results()
    
    print(f"\nGenerating summary table for {len(df)} results...")
    
    # Create summary table
    create_summary_table(df)
    
    print("\nSummary table generated successfully in urban_results/")
    print("Files created:")
    print("  - summary_table.csv")

if __name__ == "__main__":
    main()
