import csv
import os
from mip_ortools import ortools_mip_single_model as mip_model
from mip_ortools_multiple import ortools_mip_multiple_model as mip_multiple_model
from cp_ortools_mutiple import ortools_cp_multiple_model as cp_multiple_model
from cp_ortools import ortools_cp_single_simple, ortools_cp_single_complex

def run_and_save_experiments(instances, output_file="results/comparison_results.csv"):
    fieldnames = [
        "instance", "model", "parameters", "s_version", "strategy", "status", "objective", 
        "solve_time", "gap_pct", "nodes", "iterations", 
        "choices", "failures", "branches", "variables", "constraints", "is_optimal"
    ]

    file_exists = os.path.isfile(output_file)
    os.makedirs(os.path.dirname(output_file), exist_ok=True)

    if not file_exists:
        with open(output_file, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()

    models = [
        mip_model, 
        ortools_cp_single_simple, 
        ortools_cp_single_complex,  # This one will be tested with multiple search strategies
        mip_multiple_model, # This will be tested for different number of ruwnways 
        cp_multiple_model   # This will be tested for different number of ruwnways 
    ]

    search_strategies = [
        "DEFAULT",
        "EARLIEST_FIRST",
        "LATEST_FIRST",
        "SMALLEST_WINDOW",
        "HIGHEST_COST",
        "TARGET_TIME",
        "POSITION_FIRST"
    ]

    print(f"{'Instance':<10} | {'Model':<25} | {'Runways':<8} | {'s_ver':<6} | {'Strategy':<16} | {'Status':<10} | {'Obj':<10} | {'Time':<8}")
    print("-" * 120)

    for name in instances:
        for i, model_func in enumerate(models):
            
            is_multiple = (i == 3 or i == 4) 
            is_cp_complex = (i == 2)
            n_runways = 2
            running = True
            
            while running:

                versions_to_run = [False, True] if is_multiple else [None]
                cost_reached_zero = False 

                for s_ver in versions_to_run:
                    strategies_to_test = search_strategies if is_cp_complex else ["N/A"]

                    for strategy in strategies_to_test:
                        try:
                            if is_multiple:
                                res = model_func(name, n_runways, s_ver)
                            elif is_cp_complex:
                                res = model_func(name, strategy_name=strategy)
                            else:
                                res = model_func(name)

                            row = {
                                "instance": name,
                                "model": model_func.__name__,
                                "parameters": n_runways if is_multiple else "1",
                                "s_version": str(s_ver) if is_multiple else "N/A",
                                "strategy": strategy if is_cp_complex else "N/A",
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
                            print(f"{name:<10} | {row['model']:<25} | {str(row['parameters']):<8} | {row['s_version']:<6} | {row['strategy']:<16} | {str(row['status']):<10} | {str(obj_val):<10} | {row['solve_time']:<8}")

                            # --- APPEND TO CSV ---
                            with open(output_file, 'a', newline='') as f:
                                writer = csv.DictWriter(f, fieldnames=fieldnames)
                                writer.writerow(row)

                            if isinstance(obj_val, (int, float)) and obj_val <= 0.001:
                                cost_reached_zero = True

                        except Exception as e:
                            print(f"Error running {model_func.__name__} on {name} with strategy {strategy}: {e}")
                            error_row = {
                                "instance": name, 
                                "model": model_func.__name__, 
                                "strategy": strategy if is_cp_complex else "N/A",
                                "status": "Error", 
                                "objective": str(e)
                            }
                            with open(output_file, 'a', newline='') as f:
                                writer = csv.DictWriter(f, fieldnames=fieldnames)
                                writer.writerow(error_row)

                if not is_multiple:
                    running = False
                else:
                    if cost_reached_zero:
                        running = False
                    else:
                        n_runways += 1
                        if n_runways > 5: 
                            print(f"Stopping runway increment for {name} (Limit reached)")
                            running = False

    print(f"\nAll experiments finished. Results saved to {output_file}")

if __name__ == "__main__":
    test_instances = [f"airland{i}" for i in range(1,14)]
    run_and_save_experiments(test_instances)
    