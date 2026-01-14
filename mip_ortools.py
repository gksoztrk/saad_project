
from helper_file import load_data
from ortools.linear_solver import pywraplp

def ortools_mip_single_model(airland_instance):
    # Load data
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)
    Planes = range(num_planes)

    # Preprocessing Logic:
    # Instead of creating a binary variable z_ij for EVERY pair of planes, we filter them:
    U = set()  # Plane i is guaranteed to finish before j starts (no constraint needed)
    V = set()  # Plane i must land before j, but we still need to enforce the separation time S[i][j]
    W = set()  # The order is unknown (time windows overlap). The solver must decide the order using binary variables
    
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
        # e_i (earliness) and l_i (lateness)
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

    # Constraints for Uncertain Pairs (Set U):
    # We use the Big-M method to toggle constraints on/off based on z[i,j]
    # If z[i,j] = 1 (i precedes j): The term (1 - z) becomes 0, enforcing x[j] >= x[i] + S[i][j]
    # If z[i,j] = 0 (j precedes i): The term (1 - z) becomes 1, making the RHS very small (negative), effectively relaxing the constraint
    for i, j in U:
        if i < j:
            # Calculate a sufficiently large M to ensure the constraint is ignored when inactive
            M = L[i] - E[j] + S[i][j]
            solver.Add(x[j] >= x[i] + S[i][j] - M * (1 - z[i, j]))
            
            M = L[j] - E[i] + S[j][i]
            solver.Add(x[i] >= x[j] + S[j][i] - M * (1 - z[j, i]))

    solver.SetTimeLimit(60_000)
    status = solver.Solve()

    if status == pywraplp.Solver.OPTIMAL or status == pywraplp.Solver.FEASIBLE:
        return {
            "instance": airland_instance,
            "status": "optimal" if status == pywraplp.Solver.OPTIMAL else "feasible",
            "objective": objective.Value(),
            "solve_time": solver.WallTime(),  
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
