
import importlib
from ortools.linear_solver import pywraplp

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

def ortools_mip_single_model(airland_instance):
    # Load data
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)
    Planes = range(num_planes)

    # Create sets U, V, W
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

    # Create solver
    solver = pywraplp.Solver.CreateSolver('SCIP')
    if not solver:
        return {"instance": airland_instance, "status": "Solver not available"}

    # Variables
    x = {i: solver.NumVar(0, solver.infinity(), f"x_{i}") for i in Planes}
    e = {i: solver.NumVar(0, solver.infinity(), f"e_{i}") for i in Planes}
    l = {i: solver.NumVar(0, solver.infinity(), f"l_{i}") for i in Planes}
    z = {(i, j): solver.BoolVar(f"z_{i}_{j}") for i in Planes for j in Planes if i != j}

    # Objective
    objective = solver.Objective()
    for i in Planes:
        objective.SetCoefficient(e[i], c_early[i])
        objective.SetCoefficient(l[i], c_late[i])
    objective.SetMinimization()

    # Constraints
    for i in Planes:
        solver.Add(x[i] >= E[i])
        solver.Add(x[i] <= L[i])
        # TODO test if adding equations 14, 15, 16 and 17 of the paper improves performance: DONE
        # solver.Add(e[i] >= T[i] - x[i]) #14
        # solver.Add(e[i] <= T[i] - E[i]) #15
        # solver.Add(l[i] >= x[i] - T[i]) #16
        # solver.Add(l[i] <= L[i] - T[i]) #17
        solver.Add(x[i] == T[i] - e[i] + l[i])

    for i in Planes:
        for j in Planes:
            if i < j:
                solver.Add(z[i, j] + z[j, i] == 1)

    # Fix z[i,j] = 1 for pairs in V or W (pairs where i definitely lands before j)
    for i, j in V.union(W):
        solver.Add(z[i, j] == 1)

    # Add separation constraint for pairs in V
    for i, j in V:
        solver.Add(x[i] + S[i][j] <= x[j])

    for i, j in U:
        if i < j:
            M = L[i]-E[j]+S[i][j]
            solver.Add(x[j] >= x[i] + S[i][j] - M * (1 - z[i, j]))
            M = L[j]-E[i]+S[j][i]
            solver.Add(x[i] >= x[j] + S[j][i] - M * (1 - z[j, i]))

    # Solve
    #solver.SetTimeLimit(100000)  # 60 seconds in milliseconds
    status = solver.Solve()

    if status == pywraplp.Solver.OPTIMAL or status == pywraplp.Solver.FEASIBLE:
        return {
            "instance": airland_instance,
            "status": "optimal" if status == pywraplp.Solver.OPTIMAL else "feasible",
            "objective": objective.Value(),
            "solve_time": solver.WallTime(),  # Convert to seconds
            "gap": None,  # OR-Tools doesn't directly expose gap for SCIP
            "nodes": solver.nodes(),
            "iterations": solver.iterations(),
            "variables": solver.NumVariables(),
            "constraints": solver.NumConstraints(),
            "is_optimal": (status == pywraplp.Solver.OPTIMAL)
        }
    else:
        status_str = "Infeasible" if status == pywraplp.Solver.INFEASIBLE else "Unknown"
        return {
            "instance": airland_instance, 
            "status": status_str,
            "objective": None,
            "solve_time": solver.WallTime(), #/ 1000.0,
            "is_optimal": False
        }

#results = ortools_mip_single_model("airland8")
#if results['objective'] is not None:
#    print(f"Solved {results['instance']} in {results['solve_time']}ms. Cost: {results['objective']}")
#else:
#    print(f"Failed to solve {results['instance']}: {results['status']} (Time: {results['solve_time']}ms)")
