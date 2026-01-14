import importlib
from ortools.sat.python import cp_model

def load_data(instance_name):
    module_path = f"data_dat.{instance_name}"
    data = importlib.import_module(module_path)
    return (data.num_planes, data.freeze_time, data.E, data.T, data.L, data.c_early, data.c_late, data.S)

def extract_cp_sat_metrics(status, solver, model, airland_instance, objective_value, solve_time):
    status_str = {
        0: "UNKNOWN",
        1: "MODEL_INVALID",
        2: "FEASIBLE",
        3: "INFEASIBLE",
        4: "OPTIMAL"
    }.get(status, "UNKNOWN")
    
    return {
        "instance": airland_instance,
        "status": status_str,
        "objective": objective_value if objective_value is not None else "N/A",
        "solve_time": solve_time, 
        "is_optimal": (status == cp_model.OPTIMAL),
        "choices": solver.NumBooleans(), 
        "failures": solver.NumConflicts(), 
        "branches": solver.NumBranches(),
        "variables": model.Proto().variables.__len__(),
        "constraints": model.Proto().constraints.__len__(),
        "gap": 0.0 if status == cp_model.OPTIMAL else "N/A",
        "nodes": "N/A",
        "iterations": "N/A"
    }
