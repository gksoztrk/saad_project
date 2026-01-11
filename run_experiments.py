import csv
import os
import importlib

# Import your models here
# Ensure these files are in the same directory or properly installed
from mip_ortools import ortools_mip_single_model as mip_model
from mip_ortools_multiple import ortools_mip_multiple_model as mip_multiple_model
from cp_ortools_mutiple import ortools_cp_multiple_model as cp_multiple_model
from cp_ortools import ortools_cp_single_simple, ortools_cp_single_complex

def run_and_save_experiments(instances, output_file="results/comparison_results.csv"):
    
    # Define columns for the CSV
    fieldnames = [
        "instance", "model", "parameters", "s_version", "status", "objective", 
        "solve_time", "gap_pct", "nodes", "iterations", 
        "choices", "failures", "branches", "variables", "constraints", "is_optimal"
    ]

    # Check if file exists to handle header
    file_exists = os.path.isfile(output_file)
    
    # Create directory if it doesn't exist
    os.makedirs(os.path.dirname(output_file), exist_ok=True)

    # If file doesn't exist, write header immediately
    if not file_exists:
        with open(output_file, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()

    models = [mip_model, ortools_cp_single_simple, ortools_cp_single_complex, mip_multiple_model, cp_multiple_model]

    print(f"{'Instance':<10} | {'Model':<20} | {'Runways':<8} | {'s_ver':<6} | {'Status':<10} | {'Obj':<10} | {'Time':<8}")
    print("-" * 95)

    for name in instances:
        for i, model_func in enumerate(models):
            
            # Determine if this is a single or multiple runway model
            # Assuming the order is [MIP_Single, MIP_Multiple, CP_Single, CP_Multiple]
            is_multiple = (i == 3 or i == 4) 
            
            # Reset loop variables for this model/instance pair
            n_runways = 2
            running = True
            
            # Inner loop for multiple runways (runs once for single models)
            while running:
                # We need to run two passes for multiple models: s_version=False and s_version=True
                # For single models, we run once with dummy params
                versions_to_run = [False, True] if is_multiple else [None]

                cost_reached_zero = False # Flag to stop increasing runways

                for s_ver in versions_to_run:
                    try:
                        # --- EXECUTE MODEL ---
                        if is_multiple:
                            res = model_func(name, n_runways, s_ver)
                        else:
                            res = model_func(name)
                        
                        # --- PREPARE DATA ---
                        row = {
                            "instance": name,
                            "model": model_func.__name__,
                            "parameters": n_runways if is_multiple else "1",
                            "s_version": str(s_ver) if is_multiple else "N/A",
                            "status": res.get("status", "Unknown"),
                            "objective": res.get("objective", "N/A"),
                            "solve_time": round(res.get("solve_time", 0), 4),
                            
                            # MIP Metrics
                            "gap_pct": round(res.get("gap", 0) * 100, 2) if isinstance(res.get("gap"), (int, float)) else "N/A",
                            "nodes": res.get("nodes", "N/A"),
                            "iterations": res.get("iterations", "N/A"),
                            
                            # CP Metrics
                            "choices": res.get("choices", "N/A"),
                            "failures": res.get("failures", "N/A"),
                            "branches": res.get("branches", "N/A"),
                            
                            # Common Metrics
                            "variables": res.get("variables", "N/A"),
                            "constraints": res.get("constraints", "N/A"),
                            "is_optimal": res.get("is_optimal", False)
                        }

                        # --- PRINT TO CONSOLE ---
                        obj_val = row['objective']
                        print(f"{name:<10} | {row['model']:<20} | {str(row['parameters']):<8} | {row['s_version']:<6} | {str(row['status']):<10} | {str(obj_val):<10} | {row['solve_time']:<8}")

                        # --- APPEND TO CSV IMMEDIATELY ---
                        with open(output_file, 'a', newline='') as f:
                            writer = csv.DictWriter(f, fieldnames=fieldnames)
                            writer.writerow(row)

                        # --- CHECK TERMINATION CONDITION (Cost = 0) ---
                        # We only check this if objective is a valid number
                        if isinstance(obj_val, (int, float)) and obj_val <= 0.001:
                            cost_reached_zero = True

                    except Exception as e:
                        print(f"Error running {model_func.__name__} on {name}: {e}")
                        # Log error to CSV so we know it failed
                        error_row = {
                            "instance": name, "model": model_func.__name__, 
                            "status": "Error", "objective": str(e)
                        }
                        with open(output_file, 'a', newline='') as f:
                            writer = csv.DictWriter(f, fieldnames=fieldnames)
                            writer.writerow(error_row)

                # --- UPDATE LOOP LOGIC ---
                if not is_multiple:
                    # Single runway models only run once per instance
                    running = False
                else:
                    # Multiple runway models:
                    # If cost reached 0, we stop adding runways for this instance
                    if cost_reached_zero:
                        running = False
                    else:
                        n_runways += 1
                        # Safety break to prevent infinite loops on hard instances
                        if n_runways > 10: 
                            print(f"Stopping runway increment for {name} (Limit reached)")
                            running = False

    print(f"\nAll experiments finished. Results saved to {output_file}")

if __name__ == "__main__":
    # Define which instances you want to run
    test_instances = [f"airland{i}" for i in range(8, 10)]
    #test_instances = ["airland1"]
    run_and_save_experiments(test_instances)