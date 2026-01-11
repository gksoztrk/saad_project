from ortools.sat.python import cp_model
import importlib

def load_data(instance_name):
    module_path = f"data_dat.{instance_name}"
    data = importlib.import_module(module_path)

    return (
        data.num_planes,
        data.freeze_time,
        data.E,
        data.T,
        data.L,
        data.c_early,
        data.c_late,
        data.S
    )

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
        "solve_time": solve_time,  # Removido o (ms) para bater com a chave do CSV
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

def ortools_cp_single_simple(airland_instance):
    """
    MODEL 1: SIMPLE - Using basic/elementary constraints
    
    Approach:
    - Binary precedence variables z[i,j] for each pair
    - Elementary linear constraints for separation
    - Direct encoding, no global constraints
    """
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)
    Planes = range(num_planes)
    model = cp_model.CpModel()

    # Variables
    x = {i: model.NewIntVar(int(E[i]), int(L[i]), f"x_{i}") for i in Planes}
    e = {i: model.NewIntVar(0, int(T[i] - E[i]) + 1, f"e_{i}") for i in Planes}
    l = {i: model.NewIntVar(0, int(L[i] - T[i]) + 1, f"l_{i}") for i in Planes}
    z = {(i, j): model.NewBoolVar(f"z_{i}_{j}") for i in Planes for j in Planes if i != j}

    # Basic constraints
    for i in Planes:
        model.Add(x[i] == int(T[i]) - e[i] + l[i])

    for i in Planes:
        for j in Planes:
            if i < j:
                model.Add(z[(i, j)] + z[(j, i)] == 1)
                model.Add(x[j] >= x[i] + int(S[i][j])).OnlyEnforceIf(z[(i, j)])
                model.Add(x[i] >= x[j] + int(S[j][i])).OnlyEnforceIf(z[(j, i)])

    # Objective
    model.Minimize(sum(int(c_early[i]) * e[i] + int(c_late[i]) * l[i] for i in Planes))
    
    # Standard solver settings (keep identical for both models)
    solver = cp_model.CpSolver()
    solver.parameters.max_time_in_seconds = 60
    status = solver.Solve(model)
    
    obj = solver.ObjectiveValue() if status in [cp_model.OPTIMAL, cp_model.FEASIBLE] else None
    return extract_cp_sat_metrics(status, solver, model, airland_instance, obj, solver.WallTime() * 1000)


def ortools_cp_single_complex(airland_instance):
    """
    MODEL 2: COMPLEX - Using global constraints (AddAllDifferent)
    
    Approach:
    - Position variables pos[i] representing landing order
    - AddAllDifferent global constraint (positions are a permutation)
    - More compact, leverages specialized propagation
    
    Key difference from SIMPLE:
    - SIMPLE: O(n²) binary variables, pairwise constraints
    - COMPLEX: O(n) position variables, global AllDifferent constraint
    """
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)
    Planes = range(num_planes)
    model = cp_model.CpModel()

    # Landing time variables (same as SIMPLE)
    x = {i: model.NewIntVar(int(E[i]), int(L[i]), f"x_{i}") for i in Planes}
    e = {i: model.NewIntVar(0, int(T[i] - E[i]) + 1, f"e_{i}") for i in Planes}
    l = {i: model.NewIntVar(0, int(L[i] - T[i]) + 1, f"l_{i}") for i in Planes}
    
    # NEW: Position variables (this is the key difference)
    # pos[i] = position of plane i in the landing sequence (0 to n-1)
    pos = {i: model.NewIntVar(0, num_planes - 1, f"pos_{i}") for i in Planes}
    
    # GLOBAL CONSTRAINT: All positions must be different
    # This enforces that positions form a valid permutation
    model.AddAllDifferent([pos[i] for i in Planes])
    
    # Early/late constraints (same as SIMPLE)
    for i in Planes:
        model.Add(x[i] == int(T[i]) - e[i] + l[i])
    
    # Link positions to separation constraints
    # For each pair, determine ordering from position variables
    for i in Planes:
        for j in Planes:
            if i < j:
                # Boolean: does i land before j?
                i_before_j = model.NewBoolVar(f"order_{i}_{j}")
                
                # Link boolean to position comparison
                # i_before_j = 1  <=>  pos[i] < pos[j]
                model.Add(pos[i] < pos[j]).OnlyEnforceIf(i_before_j)
                model.Add(pos[i] > pos[j]).OnlyEnforceIf(i_before_j.Not())
                
                # Separation constraints (same logic as SIMPLE)
                model.Add(x[j] >= x[i] + int(S[i][j])).OnlyEnforceIf(i_before_j)
                model.Add(x[i] >= x[j] + int(S[j][i])).OnlyEnforceIf(i_before_j.Not())
    
    # Objective (same as SIMPLE)
    model.Minimize(sum(int(c_early[i]) * e[i] + int(c_late[i]) * l[i] for i in Planes))
    
    # Standard solver settings (MUST be identical to SIMPLE for fair comparison)
    solver = cp_model.CpSolver()
    solver.parameters.max_time_in_seconds = 60
    status = solver.Solve(model)
    
    obj = solver.ObjectiveValue() if status in [cp_model.OPTIMAL, cp_model.FEASIBLE] else None
    metrics = extract_cp_sat_metrics(status, solver, model, airland_instance, obj, solver.WallTime() * 1000)
    metrics["strategy"] = "ALLDIFFERENT"
    return metrics

res = ortools_cp_single_simple("airland8")
print(res)
res = ortools_cp_single_complex("airland8")
print(res)
