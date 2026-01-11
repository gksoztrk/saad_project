from ortools.sat.python import cp_model
import importlib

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
def ortools_cp_multiple_model(airland_instance, number_runways, divide_s = False):
    # Load data
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)
    Planes = range(num_planes)
    Runways = range(number_runways)  

    # FIX 1: Separation on different runways is usually 0
    if divide_s:
        s = []
        for i in S:
            carry = []
            for v in i:
                carry.append(int(v/number_runways))
            s.append(carry)
    else:
        s = [[0] * num_planes for _ in range(num_planes)]

    # Create sets U, V, W
    U = set()  # Uncertain pairs
    V = set()  # Fixed order (i before j), but separation depends on runway
    W = set()  # Fixed order, separation always satisfied by time windows
    
    for i in Planes:
        for j in Planes:
            if i != j:
                if L[i] + S[i][j] <= E[j]:
                    W.add((i, j))
                elif L[i] < E[j]:
                    V.add((i, j))
                else:
                    U.add((i, j))

    model = cp_model.CpModel()

    # --- Variables ---
    
    # Landing times
    x = {i: model.NewIntVar(int(E[i]), int(L[i]), f"x_{i}") for i in Planes}
    
    # Penalties (Costs)
    e = {i: model.NewIntVar(0, int(T[i] - E[i]) + 1, f"e_{i}") for i in Planes}
    l = {i: model.NewIntVar(0, int(L[i] - T[i]) + 1, f"l_{i}") for i in Planes}
    
    # Ordering: z[i,j] = 1 if i lands before j
    z = {(i, j): model.NewBoolVar(f"z_{i}_{j}") for i in Planes for j in Planes if i != j}
    
    # Runway assignment: y[i,k] = 1 if plane i on runway k
    y = {(i, j): model.NewBoolVar(f"y_{i}_{j}") for i in Planes for j in Runways}
    
    # Same runway: r[i,j] = 1 if i and j are on the same runway
    r = {(i, j): model.NewBoolVar(f"r_{i}_{j}") for i in Planes for j in Planes if i != j}

    # --- Constraints ---

    # 1. Cost calculation
    for i in Planes:
        model.Add(x[i] == int(T[i]) - e[i] + l[i])

    # 2. Runway assignment (exactly one)
    for i in Planes:
        model.Add(sum(y[(i, k)] for k in Runways) == 1)

    # 3. Order constraints (Symmetry)
    for i in Planes:
        for j in Planes:
            if i < j:
                model.Add(z[(i, j)] + z[(j, i)] == 1)
                model.Add(r[(i, j)] == r[(j, i)]) # Symmetry for r

                # Link r[i,j] to y variables
                # If y[i,k] and y[j,k] are both 1, then r[i,j] MUST be 1.
                # Since we minimize cost (and separation usually increases cost), 
                # the solver naturally prefers r=0. We only need to force r=1.
                for k in Runways:
                    # Logic: IF (i on k) AND (j on k) THEN (same runway)
                    # Equivalent to: r[i,j] >= y[i,k] + y[j,k] - 1
                    model.Add(r[(i, j)] >= y[(i, k)] + y[(j, k)] - 1)

    # 4. Fix Order for V and W
    for i, j in V.union(W):
        model.Add(z[(i, j)] == 1)

    # 5. Separation Constraints (The Native CP Way)
    # We apply this to both U (uncertain order) and V (fixed order)
    # W is skipped because time windows handle it naturally.
    
    for i, j in U.union(V):
        # We only define the constraint "IF i lands before j..."
        # The logic z[(i,j)] handles whether this rule is active or not.
        
        # Case A: Same Runway (r=1) -> Use S[i][j]
        # "If i before j AND same runway, THEN x[j] >= x[i] + S[i][j]"
        model.Add(x[j] >= x[i] + int(S[i][j])).OnlyEnforceIf([z[(i, j)], r[(i, j)]])
        
        # Case B: Different Runway (r=0) -> Use s[i][j] (usually 0)
        # "If i before j AND diff runway, THEN x[j] >= x[i] + s[i][j]"
        model.Add(x[j] >= x[i] + int(s[i][j])).OnlyEnforceIf([z[(i, j)], r[(i, j)].Not()])

    # --- Objective ---
    objective_terms = []
    for i in Planes:
        # Note: Scaled by 100 or just int() depending on data precision requirement
        objective_terms.append(int(c_early[i]) * e[i]) 
        objective_terms.append(int(c_late[i]) * l[i])

    model.Minimize(sum(objective_terms))

    # --- Solve ---
    solver = cp_model.CpSolver()
    solver.parameters.max_time_in_seconds = 300
    # solver.parameters.log_search_progress = True 
    
    status = solver.Solve(model)

    if status in [cp_model.OPTIMAL, cp_model.FEASIBLE]:
        objective_value = solver.ObjectiveValue()
        return extract_cp_sat_metrics(status, solver, model, airland_instance, objective_value, solver.WallTime() * 1000)
    else:
        return extract_cp_sat_metrics(status, solver, model, airland_instance, None, solver.WallTime() * 1000)

# Run Example
#res = ortools_cp_multiple_model("airland2", 2) # Test with 2 runways
#print(f"Instance: {res['instance']} | Status: {res['status']} | Cost: {res['objective']}")