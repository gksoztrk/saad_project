import csv
from mip import mip_model
from cp import cp_basic_model, cp_complex_model

def run_and_save_experiments(instances, output_file="results/mip_results.csv"):
    results_list = []

    print(f"{'Instance':<15} | {'Status':<12} | {'Objective':<12} | {'Time (s)':<10} | {'Gap (%)':<8}")
    print("-" * 65)

    for name in instances:
        for model in [mip_model, cp_basic_model, cp_complex_model]:
            print(f"Running {model.__name__} on {name}...")
            res = model(name)

            gap = res.get("gap", None)
            if gap == "N/A":
                gap = 0
            elif gap is not None:
                gap = round(gap * 100, 2)  # Convert to percentage


            if res["status"] == "Infeasible" or "objective" not in res:
                row = {
                    "instance": name,
                    "status": res.get("status", "Failed"),
                    "objective": "N/A",
                    "solve_time": res.get("solve_time", 0),
                    "gap": "N/A"
                }
            else:
                row = {
                    "instance": res["instance"],
                    "status": res["status"],
                    "objective": res["objective"],
                    "solve_time": round(res["solve_time"], 4),
                    "gap": gap
                }
            
            row["model"] = model.__name__
            results_list.append(row)
            
            # Print progress to console
            print(f"{row['instance']:<15} | {str(row['status']):<12} | {row['objective']:<12} | {row['solve_time']:<10} | {row['gap']:<8}")

        

    # Write to CSV
    keys = results_list[0].keys()
    with open(output_file, 'w', newline='') as f:
        dict_writer = csv.DictWriter(f, fieldnames=keys)
        dict_writer.writeheader()
        dict_writer.writerows(results_list)
    
    print(f"\nResults successfully saved to {output_file}")

if __name__ == "__main__":
    test_instances = [f"airland{i}" for i in range(4, 5)]
    run_and_save_experiments(test_instances)