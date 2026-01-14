from helper_file import load_data
from ortools.linear_solver import pywraplp

def ortools_mip_multiple_model(airland_instance, number_runways, divide_s = False):
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)

    if divide_s: # s list controls the different problem definitions. With this activated, planes cannot land on different runways at the same time (there is a penalty associated).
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

    # Preprocessing Logic:
    # Instead of creating a binary variable z_ij for EVERY pair of planes, we filter them:
    U = set()  # Plane i is guaranteed to finish before j starts (no constraint needed).
    V = set()  # Plane i must land before j, but we still need to enforce the separation time S[i][j].
    W = set()  # The order is unknown (time windows overlap). The solver must decide the order using binary variables.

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

    solver = pywraplp.Solver.CreateSolver('SCIP')
    if not solver:
        return {"instance": airland_instance, "status": "Solver not available"}

    # Variables
    x = {i: solver.NumVar(0, solver.infinity(), f"x_{i}") for i in Planes}
    e = {i: solver.NumVar(0, solver.infinity(), f"e_{i}") for i in Planes}
    l = {i: solver.NumVar(0, solver.infinity(), f"l_{i}") for i in Planes}
    z = {(i, j): solver.BoolVar(f"z_{i}_{j}") for i in Planes for j in Planes if i != j}
    # New Binary Variables for Multiple Runways:
    # y[i, k]: 1 if plane 'i' is assigned to runway 'k'.
    # r[i, j]: 1 if planes 'i' and 'j' are assigned to the SAME runway (regardless of which one).
    y = {(i, j): solver.BoolVar(f"y_{i}_{j}") for i in Planes for j in Runways}
    r = {(i, j): solver.BoolVar(f"r_{i}_{j}") for i in Planes for j in Planes if i != j}

    # Minimize the weighted sum of earliness and tardiness.
    # Cost = (Cost_Early * Minutes_Early) + (Cost_Late * Minutes_Late)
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
        # AFTER TESTING WE CONCLUDED THAT THIS FORMULAS ACTUALLY WORSEN THE PERFORMANCE, so we dont use them

        # Linearization of the Objective:
        # Since |x_i - T_i| is non-linear, we split the deviation into two non-negative variables:
        # e_i (earliness) and l_i (lateness).      
        solver.Add(x[i] == T[i] - e[i] + l[i])
        solver.Add(sum(y[i, j] for j in Runways) == 1) # Each plane must land on exactly one runway

    for i in Planes:
        for j in Planes:
            if i < j:
                solver.Add(z[i, j] + z[j, i] == 1)
                solver.Add(r[i, j] - r[j, i] == 0)

    
    # Fix z[i,j] = 1 for pairs in V or W (pairs where i definitely lands before j)
    for i, j in V.union(W):
        solver.Add(z[i, j] == 1)

    for i, j in V:
        # Dynamic Separation Logic:
        # We need to enforce x[j] >= x[i] + Separation.
        # But 'Separation' changes based on r[i,j]:
        # - If r[i,j] = 1 (same runway): Term becomes S[i][j] * 1 + s[i][j] * 0  -> uses S (Standard separation)
        # - If r[i,j] = 0 (diff runway): Term becomes S[i][j] * 0 + s[i][j] * 1  -> uses s (Reduced separation)
        sep_same = S[i][j]
        sep_diff = s[i][j]
        solver.Add(x[j] >= x[i] + sep_same * r[i, j] + sep_diff * (1 - r[i, j]))

    for i, j in U:
        if i < j:
            # Combined Logic:
            # 1. (1 - z[i,j]) handles the Big-M relaxation (ignores constraint if order is wrong).
            # 2. (S*r + s*(1-r)) handles the dynamic separation amount.
            M = L[i]-E[j]+max(S[i][j], s[i][j])
            solver.Add(x[j] >= x[i] + S[i][j]*r[i, j] + s[i][j]*(1-r[i, j]) - M * (1 - z[i, j]))
            
            M = L[j]-E[i]+max(S[j][i], s[j][i])
            solver.Add(x[i] >= x[j] + S[j][i]*r[j, i] + s[j][i]*(1-r[j, i]) - M * (1 - z[j, i]))
    
    # Linking Constraints:
    # This forces r[i,j] to be True if both planes are on the same runway k.
    # Logic: If y[i,k]=1 and y[j,k]=1, then sum is 2. 
    # Equation: r[i,j] >= 1 + 1 - 1  =>  r[i,j] >= 1.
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
            "solve_time": solver.WallTime(),  
            "gap": None,  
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