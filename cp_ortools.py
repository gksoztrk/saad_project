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

def cp_model_ortools(airland_instance):
    """
    Convert basic CP model using OR-Tools CP-SAT solver.
    Matches the structure and constraints from mip_ortools.py
    Variables: x[i] = landing time, e[i] = early penalty, l[i] = late penalty, z[i,j] = ordering
    """
    # Load data
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)
    Planes = range(num_planes)

    # Create sets U, V, W (same as in mip_ortools.py)
    U = set()  # Uncertain pairs (overlap in time windows)
    V = set()  # Pairs where i definitely before j, but separation constraint needed
    W = set()  # Pairs where i definitely before j, and separation automatically satisfied
    
    for i in Planes:
        for j in Planes:
            if i != j:
                # If L[i] + S[i][j] <= E[j], then i lands before j with separation satisfied
                if L[i] + S[i][j] <= E[j]:
                    W.add((i, j))
                # If L[i] < E[j] but separation constraint is needed
                elif L[i] < E[j]:
                    V.add((i, j))
                # Otherwise, uncertain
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

    # Constraints: x[i] = T[i] - e[i] + l[i]
    for i in Planes:
        model.Add(x[i] == int(T[i]) - e[i] + l[i])

    # Constraint: z[i,j] + z[j,i] == 1 for all pairs i < j
    for i in Planes:
        for j in Planes:
            if i < j:
                model.Add(z[(i, j)] + z[(j, i)] == 1)

    # Fix z[i,j] = 1 for pairs in V or W (pairs where i definitely lands before j)
    for i, j in V.union(W):
        model.Add(z[(i, j)] == 1)

    # Add separation constraint for pairs in V: x[i] + S[i][j] <= x[j]
    for i, j in V:
        model.Add(x[i] + int(S[i][j]) <= x[j])

    # Add separation constraints for pairs in U using big-M formulation
    for i, j in U:
        if i < j:
            M = int(L[i] - E[j] + S[i][j])
            model.Add(x[j] >= x[i] + int(S[i][j]) - M * (1 - z[(i, j)]))
            M = int(L[j] - E[i] + S[j][i])
            model.Add(x[i] >= x[j] + int(S[j][i]) - M * z[(i, j)])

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
res = cp_model_ortools("airland8")
print(res)
