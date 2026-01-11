import importlib
from ortools.linear_solver import pywraplp

def load_data(instance_name):
    module_path = f"data_dat.{instance_name}"
    data = importlib.import_module(module_path)
    return (data.num_planes, data.freeze_time, data.E, data.T, data.L, data.c_early, data.c_late, data.S)

def ortools_mip_multiple_model(airland_instance, number_runways, divide_s = False):
    # Load data
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)
    Planes = range(num_planes)
    Runways = range(number_runways)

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
    U = set() # Uncertain order
    V = set() # Fixed order (i before j), but separation needs checking
    W = set() # Fixed order, separation automatically satisfied by time windows

    for i in Planes:
        for j in Planes:
            if i != j:
                if L[i] + S[i][j] <= E[j]:
                    W.add((i, j))
                elif L[i] < E[j]:
                    V.add((i, j))
                else:
                    U.add((i, j))

    solver = pywraplp.Solver.CreateSolver('SCIP')
    if not solver:
        return {"instance": airland_instance, "status": "Solver not available"}

    # Variables
    x = {i: solver.NumVar(E[i], L[i], f"x_{i}") for i in Planes} # Bound variables immediately
    e = {i: solver.NumVar(0, solver.infinity(), f"e_{i}") for i in Planes}
    l = {i: solver.NumVar(0, solver.infinity(), f"l_{i}") for i in Planes}
    
    # z[i,j] = 1 if i lands before j
    z = {(i, j): solver.BoolVar(f"z_{i}_{j}") for i in Planes for j in Planes if i != j}
    
    # y[i,k] = 1 if plane i lands on runway k
    y = {(i, j): solver.BoolVar(f"y_{i}_{j}") for i in Planes for j in Runways}
    
    # r[i,j] = 1 if i and j land on the SAME runway
    r = {(i, j): solver.BoolVar(f"r_{i}_{j}") for i in Planes for j in Planes if i != j}

    # Objective
    objective = solver.Objective()
    for i in Planes:
        objective.SetCoefficient(e[i], c_early[i])
        objective.SetCoefficient(l[i], c_late[i])
    objective.SetMinimization()

    # Constraints
    for i in Planes:
        # Time Windows (redundant if set in NumVar, but good for safety)
        solver.Add(x[i] >= E[i]) 
        solver.Add(x[i] <= L[i])
        
        # Deviation costs
        solver.Add(x[i] == T[i] - e[i] + l[i])
        
        # Runway assignment (exactly one)
        solver.Add(sum(y[i, k] for k in Runways) == 1)

    # Logic for r[i,j] (Same Runway) and z[i,j] (Order)
    for i in Planes:
        for j in Planes:
            if i < j:
                # Order variables
                solver.Add(z[i, j] + z[j, i] == 1)
                
                # Same runway logic: r[i,j] == r[j,i]
                solver.Add(r[i, j] - r[j, i] == 0)

                # Link r[i,j] to y[i,k] and y[j,k]
                # If both on runway k, then r[i,j] must be 1.
                # Since we minimize, the solver prefers r=0, so we only need the lower bound.
                for k in Runways:
                    solver.Add(r[i, j] >= y[i, k] + y[j, k] - 1)

    # FIX 2: Handle V correctly
    # Combine V and W to fix z variables
    for i, j in V.union(W):
        solver.Add(z[i, j] == 1)

    # Separation Constraints
    # We apply this to U AND V. 
    # W is skipped because time windows (L[i] + S[i][j] <= E[j]) guarantee separation even on same runway.
    
    for i, j in U.union(V): 
        # Calculate Big M
        # The tightest M is L[i] - E[j] + MaxSeparation
        M = L[i] - E[j] + S[i][j] 
        
        # Logic: 
        # If z[i,j]=1 (i before j):
        #   If same runway (r=1): x[j] >= x[i] + S[i][j]
        #   If diff runway (r=0): x[j] >= x[i] + s[i][j]
        # If z[i,j]=0 (j before i): constraint relaxed by M
        
        solver.Add(x[j] >= x[i] + S[i][j]*r[i, j] + s[i][j]*(1-r[i, j]) - M * (1 - z[i, j]))

    # Solve
    solver.SetTimeLimit(100000)  # 60 seconds in milliseconds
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
#results = ortools_mip_multiple_model("airland6", 3) # Try with 2 runways
#if results['objective'] is not None:
#    print(f"Solved {results['instance']} in {results['solve_time']}ms. Cost: {results['objective']}")
#else:
#    print(f"Failed: {results['status']}")