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


def ortools_cp_single_complex(airland_instance, strategy_name="DEFAULT"):
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)
    Planes = range(num_planes)
    model = cp_model.CpModel()

    # Variables
    x = {i: model.NewIntVar(int(E[i]), int(L[i]), f"x_{i}") for i in Planes}
    e = {i: model.NewIntVar(0, int(T[i] - E[i]) + 1, f"e_{i}") for i in Planes}
    l = {i: model.NewIntVar(0, int(L[i] - T[i]) + 1, f"l_{i}") for i in Planes}
    
    # Position variables (key difference from SIMPLE)
    pos = {i: model.NewIntVar(0, num_planes - 1, f"pos_{i}") for i in Planes}
    
    # GLOBAL CONSTRAINT
    model.AddAllDifferent([pos[i] for i in Planes])
    
    # Constraints
    for i in Planes:
        model.Add(x[i] == int(T[i]) - e[i] + l[i])
    
    for i in Planes:
        for j in Planes:
            if i < j:
                i_before_j = model.NewBoolVar(f"order_{i}_{j}")
                model.Add(pos[i] < pos[j]).OnlyEnforceIf(i_before_j)
                model.Add(pos[i] > pos[j]).OnlyEnforceIf(i_before_j.Not())
                model.Add(x[j] >= x[i] + int(S[i][j])).OnlyEnforceIf(i_before_j)
                model.Add(x[i] >= x[j] + int(S[j][i])).OnlyEnforceIf(i_before_j.Not())
    
    # Objective
    model.Minimize(sum(int(c_early[i]) * e[i] + int(c_late[i]) * l[i] for i in Planes))
    
    # === APPLY SEARCH STRATEGY ===
    _apply_search_strategy_complex(model, x, pos, E, T, L, c_early, c_late, Planes, strategy_name)
    
    # Solve
    solver = cp_model.CpSolver()
    solver.parameters.max_time_in_seconds = 20
    
    # Handle random seed strategies
    if strategy_name.startswith("RANDOM_SEED_"):
        seed = int(strategy_name.split("_")[-1])
        solver.parameters.random_seed = seed
    
    status = solver.Solve(model)
    
    obj = solver.ObjectiveValue() if status in [cp_model.OPTIMAL, cp_model.FEASIBLE] else None
    metrics = extract_cp_sat_metrics(status, solver, model, airland_instance, obj, solver.WallTime() * 1000)
    metrics["strategy"] = strategy_name
    return metrics

def _apply_search_strategy_complex(model, x, pos, E, T, L, c_early, c_late, Planes, strategy_name):
    """
    Apply search strategy for COMPLEX formulation.
    
    This function adds DecisionStrategy to the model based on the chosen strategy.
    For COMPLEX, we can use strategies on position variables OR landing time variables.
    """
    if strategy_name == "DEFAULT":
        return
    
    elif strategy_name == "EARLIEST_FIRST":
        sorted_planes = sorted(Planes, key=lambda i: E[i])
        x_vars = [x[i] for i in sorted_planes]
        model.AddDecisionStrategy(
            x_vars,
            cp_model.CHOOSE_FIRST,
            cp_model.SELECT_MIN_VALUE
        )
    
    elif strategy_name == "LATEST_FIRST":
        sorted_planes = sorted(Planes, key=lambda i: L[i], reverse=True)
        x_vars = [x[i] for i in sorted_planes]
        model.AddDecisionStrategy(
            x_vars,
            cp_model.CHOOSE_FIRST,
            cp_model.SELECT_MAX_VALUE
        )
    
    elif strategy_name == "SMALLEST_WINDOW":
        sorted_planes = sorted(Planes, key=lambda i: L[i] - E[i])
        x_vars = [x[i] for i in sorted_planes]
        model.AddDecisionStrategy(
            x_vars,
            cp_model.CHOOSE_FIRST,
            cp_model.SELECT_MIN_VALUE
        )
    
    elif strategy_name == "HIGHEST_COST":
        sorted_planes = sorted(Planes, key=lambda i: c_early[i] + c_late[i], reverse=True)
        x_vars = [x[i] for i in sorted_planes]
        model.AddDecisionStrategy(
            x_vars,
            cp_model.CHOOSE_FIRST,
            cp_model.SELECT_MIN_VALUE
        )
    
    elif strategy_name == "TARGET_TIME":
        for i in Planes:
            model.AddHint(x[i], int(T[i]))
        
        model.AddDecisionStrategy(
            [x[i] for i in Planes],
            cp_model.CHOOSE_MIN_DOMAIN_SIZE,
            cp_model.SELECT_MIN_VALUE
        )
    
    elif strategy_name == "POSITION_FIRST":
        # Unique to COMPLEX: decide positions before landing times
        # This exploits the AddAllDifferent constraint
        model.AddDecisionStrategy(
            [pos[i] for i in Planes],
            cp_model.CHOOSE_MIN_DOMAIN_SIZE,
            cp_model.SELECT_MIN_VALUE
        )
        # Then decide landing times
        model.AddDecisionStrategy(
            [x[i] for i in Planes],
            cp_model.CHOOSE_MIN_DOMAIN_SIZE,
            cp_model.SELECT_MIN_VALUE
        )
    
    elif strategy_name.startswith("RANDOM_SEED_"):
        model.AddDecisionStrategy(
            [x[i] for i in Planes],
            cp_model.CHOOSE_FIRST,
            cp_model.SELECT_MIN_VALUE
        )
    
    else:
        raise ValueError(f"Unknown strategy: {strategy_name}")
    
strategies = [
        "DEFAULT",
        "EARLIEST_FIRST",
        "LATEST_FIRST", 
        "SMALLEST_WINDOW",
        "HIGHEST_COST",
        "TARGET_TIME",
    ]

for s in strategies:
    res = ortools_cp_single_complex("airland8", s)
    print(res)