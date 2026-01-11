import csv
#from mip import mip_model
#from cp import cp_basic_model, cp_complex_model
from mip_ortools import ortools_model as mip_model
from mip_ortools_multiple import ortools_model as mip_multiple_model
from cp_ortools import cp_model_ortools as cp_basic_model


def run_and_save_experiments(instances, output_file="results/comparison_results.csv"):
    results_list = []
    
    models = [mip_model, cp_basic_model, cp_complex_model]
    for name in instances:
        for model_func in models:
            try:
                # Executar o modelo
                res = model_func(name)
                
                # Criar linha com valores base para garantir consistência no CSV
                row = {
                    "instance": name,
                    "model": model_func.__name__,
                    "status": res.get("status", "Unknown"),
                    "objective": res.get("objective", "N/A"),
                    "solve_time": round(res.get("solve_time", 0), 4),
                    # Métricas de MIP
                    "gap_pct": round(res.get("gap", 0) * 100, 2) if isinstance(res.get("gap"), (int, float)) else "N/A",
                    "nodes": res.get("nodes", "N/A"),
                    "iterations": res.get("iterations", "N/A"),
                    # Métricas de CP
                    "choices": res.get("choices", "N/A"),
                    "failures": res.get("failures", "N/A"),
                    "branches": res.get("branches", "N/A"),
                    # Métricas comuns
                    "variables": res.get("variables", "N/A"),
                    "constraints": res.get("constraints", "N/A"),
                    "is_optimal": res.get("is_optimal", False)
                }

                results_list.append(row)
                
                # Print resumido na consola
                print(f"{name:<12} | {row['model']:<16} | {str(row['status']):<12} | {str(row['objective']):<10} | {row['solve_time']:<8}")
            
            except Exception as e:
                print(f"Erro ao executar {model_func.__name__} em {name}: {e}")

        

    # Write to CSV
    keys = results_list[0].keys()
    with open(output_file, 'w', newline='') as f:
        dict_writer = csv.DictWriter(f, fieldnames=keys)
        dict_writer.writeheader()
        dict_writer.writerows(results_list)
    
    print(f"\nResults successfully saved to {output_file}")

if __name__ == "__main__":
    test_instances = [f"airland{i}" for i in range(1, 6)]
    run_and_save_experiments(test_instances)