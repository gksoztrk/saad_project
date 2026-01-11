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
    """Extract metrics from CP-SAT solver"""
    status_str = {
        0: "OPTIMAL",
        1: "FEASIBLE",
        2: "INFEASIBLE",
        3: "MODEL_INVALID",
        4: "UNKNOWN"
    }.get(status, "UNKNOWN")
    
    return {
        "instance": airland_instance,
        "status": status_str,
        "objective": objective_value if objective_value is not None else None,
        "solve_time (ms)": solve_time,
        "is_optimal": (status == cp_model.OPTIMAL)
    }

def cp_model_ortools(airland_instance, number_runways):
    """
    Convert basic CP model using OR-Tools CP-SAT solver for multiple runways.
    Matches the structure and constraints from mip_ortools_multiple.py
    Variables: x[i], e[i], l[i], z[i,j], y[i,j] (runway assignment), r[i,j] (same runway)
    """
    # Load data
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)
    Planes = range(num_planes)
    Runways = range(number_runways)  

    s = []
    for c in S:
        carry = []
        for v in c:
            carry.append(v/number_runways)
        s.append(carry)

    # Create sets U, V, W
    U = set()  # Uncertain pairs (overlap in time windows)
    V = set()  # Pairs where i definitely before j, but separation constraint needed
    W = set()  # Pairs where i definitely before j, and separation automatically satisfied
    
    for i in Planes:
        for j in Planes:
            if i != j:
                if L[i] + S[i][j] <= E[j]:
                    W.add((i, j))
                elif L[i] < E[j]:
                    V.add((i, j))
                else:
                    U.add((i, j))

    # Create model
    model = cp_model.CpModel()

    # Decision variables: landing times x[i] with domain [E[i], L[i]]
    x = {i: model.NewIntVar(int(E[i]), int(L[i]), f"x_{i}") for i in Planes}
    
    # Early and late penalty variables
    e = {i: model.NewIntVar(0, int(T[i] - E[i]) + 1, f"e_{i}") for i in Planes}
    l = {i: model.NewIntVar(0, int(L[i] - T[i]) + 1, f"l_{i}") for i in Planes}
    
    # Binary ordering variables z[i,j] = 1 if plane i lands before j
    z = {(i, j): model.NewBoolVar(f"z_{i}_{j}") for i in Planes for j in Planes if i != j}
    
    # Binary runway assignment variables y[i,j] = 1 if plane i lands on runway j
    y = {(i, j): model.NewBoolVar(f"y_{i}_{j}") for i in Planes for j in Runways}
    
    # Binary same-runway variables r[i,j] = 1 if planes i and j land on same runway
    r = {(i, j): model.NewBoolVar(f"r_{i}_{j}") for i in Planes for j in Planes if i != j}

    # Constraints: x[i] = T[i] - e[i] + l[i]
    for i in Planes:
        model.Add(x[i] == int(T[i]) - e[i] + l[i])

    # Each plane lands on exactly one runway
    for i in Planes:
        model.Add(sum(y[(i, j)] for j in Runways) == 1)

    # Constraint: z[i,j] + z[j,i] == 1 for all pairs i < j
    for i in Planes:
        for j in Planes:
            if i < j:
                model.Add(z[(i, j)] + z[(j, i)] == 1)

    # r[i,j] - r[j,i] == 0 (symmetric)
    for i in Planes:
        for j in Planes:
            if i < j:
                model.Add(r[(i, j)] - r[(j, i)] == 0)

    # Fix z[i,j] = 1 for pairs in V or W
    for i, j in V.union(W):
        model.Add(z[(i, j)] == 1)

    # Add separation constraint for pairs in V
    for i, j in V:
        model.Add(x[i] + int(S[i][j]) <= x[j])

    # Add separation constraints for pairs in U (different or same runway)
    for i, j in U:
        if i < j:
            # If different runway: use S[i][j], if same runway: use s[i][j]
            # x[j] >= x[i] + S[i][j]*r[i,j] + s[i][j]*(1-r[i,j]) - M*(1-z[i,j])
            M = int(L[i] - E[j] + max(S[i][j], s[i][j]))
            separation_forward = int(S[i][j]) * r[(i, j)] + int(s[i][j]) * (1 - r[(i, j)])
            model.Add(x[j] >= x[i] + separation_forward - M * (1 - z[(i, j)]))
            
            # x[i] >= x[j] + S[j][i]*r[j,i] + s[j][i]*(1-r[j,i]) - M*(1-z[j,i])
            M = int(L[j] - E[i] + max(S[j][i], s[j][i]))
            separation_backward = int(S[j][i]) * r[(j, i)] + int(s[j][i]) * (1 - r[(j, i)])
            model.Add(x[i] >= x[j] + separation_backward - M * (1 - z[(j, i)]))

    # r[i,j] >= y[i,k] + y[j,k] - 1 for all runways k
    for i in Planes:
        for j in Planes:
            for k in Runways:
                if i < j:
                    model.Add(r[(i, j)] >= y[(i, k)] + y[(j, k)] - 1)

    # Objective function: minimize sum of c_early[i] * e[i] + c_late[i] * l[i]
    objective_terms = []
    for i in Planes:
        objective_terms.append(int(c_early[i]) * e[i])
        objective_terms.append(int(c_late[i]) * l[i])

    model.Minimize(sum(objective_terms))

    # Solve
    solver = cp_model.CpSolver()
    solver.parameters.max_time_in_seconds = 300
    solver.parameters.log_search_progress = True
    
    status = solver.Solve(model)

    if status in [cp_model.OPTIMAL, cp_model.FEASIBLE]:
        # Calculate final objective value
        objective_value = 0
        for i in Planes:
            e_val = solver.Value(e[i])
            l_val = solver.Value(l[i])
            objective_value += int(c_early[i]) * e_val + int(c_late[i]) * l_val
        
        return extract_cp_sat_metrics(status, solver, model, airland_instance, objective_value, solver.WallTime() * 1000)
    else:
        return extract_cp_sat_metrics(status, solver, model, airland_instance, None, solver.WallTime() * 1000)

# Run example
res = cp_model_ortools("airland2", 1)
print(res)
