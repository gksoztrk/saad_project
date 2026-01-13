from helper_file import load_data
from ortools.linear_solver import pywraplp

def ortools_mip_multiple_model(airland_instance, number_runways, divide_s = False):
    num_planes, _, E, T, L, c_early, c_late, S = load_data(airland_instance)

    if divide_s:
        s = []
        for i in S:
            carry = []
            for v in i:
                carry.append(int(v/number_runways))
            s.append(carry)
    else:
        s = [[0] * num_planes for _ in range(num_planes)]
    
    Planes = range(num_planes)
    Runways = range(number_runways)  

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
    # TODO test if changing x to continuous improves performance: DONE
    x = {i: solver.NumVar(0, solver.infinity(), f"x_{i}") for i in Planes}
    e = {i: solver.NumVar(0, solver.infinity(), f"e_{i}") for i in Planes}
    l = {i: solver.NumVar(0, solver.infinity(), f"l_{i}") for i in Planes}
    z = {(i, j): solver.BoolVar(f"z_{i}_{j}") for i in Planes for j in Planes if i != j}
    # if plane i lands on runway j
    y = {(i, j): solver.BoolVar(f"y_{i}_{j}") for i in Planes for j in Runways}
    # if planes i and j land on the same runway
    r = {(i, j): solver.BoolVar(f"r_{i}_{j}") for i in Planes for j in Planes if i != j}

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
        # Each plane must land on exactly one runway
        solver.Add(sum(y[i, j] for j in Runways) == 1)

    for i in Planes:
        for j in Planes:
            if i < j:
                solver.Add(z[i, j] + z[j, i] == 1)
                solver.Add(r[i, j] - r[j, i] == 0)

    
    # Fix z[i,j] = 1 for pairs in V or W (pairs where i definitely lands before j)
    for i, j in V.union(W):
        solver.Add(z[i, j] == 1)

    ######### OLD WRONG CODE#######
    # Add separation constraint for pairs in V
    #for i, j in V:
    #    solver.Add(x[i] + S[i][j] <= x[j])
    ################################

    # Correct handling for V: Order is fixed, but separation depends on Runway (r)
    for i, j in V:
        # Logic: x[j] >= x[i] + (S if same runway, else s)
        # Linearized: x[j] >= x[i] + S*r + s*(1-r)
        sep_same = S[i][j]
        sep_diff = s[i][j]
        solver.Add(x[j] >= x[i] + sep_same * r[i, j] + sep_diff * (1 - r[i, j]))

    for i, j in U:
        if i < j:
            M = L[i]-E[j]+max(S[i][j], s[i][j])
            solver.Add(x[j] >= x[i] + S[i][j]*r[i, j] + s[i][j]*(1-r[i, j]) - M * (1 - z[i, j]))
            M = L[j]-E[i]+max(S[j][i], s[j][i])
            solver.Add(x[i] >= x[j] + S[j][i]*r[j, i] + s[j][i]*(1-r[j, i]) - M * (1 - z[j, i]))
    
    for i in Planes:
        for j in Planes:
            for k in Runways:
                if i < j:
                    solver.Add(r[i, j] >= y[i, k] + y[j, k] - 1)

    # Solve
    solver.SetTimeLimit(60_000)
    status = solver.Solve()

    if status == pywraplp.Solver.OPTIMAL or status == pywraplp.Solver.FEASIBLE:
        return {
            "instance": airland_instance,
            "status": "optimal" if status == pywraplp.Solver.OPTIMAL else "feasible",
            "objective": objective.Value(),
            "solve_time": solver.WallTime(),  # Already in milliseconds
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
            "solve_time": solver.WallTime(),
            "is_optimal": False
        }
# Test
#results = ortools_mip_multiple_model("airland4", 2, False) # Try with 2 runways
#print(results)
#results = ortools_mip_multiple_model("airland4", 2, True) # Try with 2 runways
#print(results)

#if results['objective'] is not None:
#    print(f"Solved {results['instance']} in {results['solve_time']}ms. Cost: {results['objective']}")
#else:
#    print(f"Failed: {results['status']}")