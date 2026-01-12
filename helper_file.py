import importlib
from ortools.sat.python import cp_model

def load_data(instance_name):
    module_path = f"data_dat.{instance_name}"
    data = importlib.import_module(module_path)
    return (data.num_planes, data.freeze_time, data.E, data.T, data.L, data.c_early, data.c_late, data.S)

def extract_cp_sat_metrics(status, solver, model, airland_instance, objective_value, solve_time):
    """Extrai métricas detalhadas do solver CP-SAT para o CSV"""
    
    status_str = {
        0: "UNKNOWN",
        1: "MODEL_INVALID",
        2: "FEASIBLE",
        3: "INFEASIBLE",
        4: "OPTIMAL"
    }.get(status, "UNKNOWN")
    
    # Nota: CP-SAT usa nomes ligeiramente diferentes para métricas de busca
    return {
        "instance": airland_instance,
        "status": status_str,
        "objective": objective_value if objective_value is not None else "N/A",
        "solve_time": solve_time/1000,  # Removido o (ms) para bater com a chave do CSV
        "is_optimal": (status == cp_model.OPTIMAL),
        
        # Métricas de Busca (Search Metrics)
        "choices": solver.NumBooleans(), # Aproximação para decisões lógicas
        "failures": solver.NumConflicts(), # Em CP-SAT, conflitos são as falhas
        "branches": solver.NumBranches(),
        
        # Métricas do Modelo (Structure Metrics)
        "variables": model.Proto().variables.__len__(),
        "constraints": model.Proto().constraints.__len__(),
        
        # Métricas de MIP (Geralmente N/A para CP, mas preenchemos para evitar erros)
        "gap": 0.0 if status == cp_model.OPTIMAL else "N/A",
        "nodes": "N/A",
        "iterations": "N/A"
    }