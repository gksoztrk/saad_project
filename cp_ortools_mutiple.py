from ortools.sat.python import cp_model
from helper_file import *

def ortools_cp_multiple_model(airland_instance, number_runways, divide_s = False):
    num_planes, freeze_time, E, T, L, c_early, c_late, S= load_data(airland_instance)
    Planes = range(num_planes)
    Runways = range(number_runways)  # Assuming 3 runways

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

    # We process U and V together because they both need runway-dependent separation.
    # U determines order dynamically; V has fixed order (z=1), but still needs runway logic.
    for i, j in U.union(V):
        
        # Define the separations for this pair
        sep_same = int(S[i][j])
        sep_diff = int(s[i][j])

        # Constraint 1: If i lands before j...
        # Logic: (i before j) AND (Same Runway) => x[j] >= x[i] + S
        model.Add(x[j] >= x[i] + sep_same).OnlyEnforceIf([z[(i, j)], r[(i, j)]])
        
        # Logic: (i before j) AND (Diff Runway) => x[j] >= x[i] + s
        model.Add(x[j] >= x[i] + sep_diff).OnlyEnforceIf([z[(i, j)], r[(i, j)].Not()])

        # Constraint 2: If j lands before i... (Only needed for U, but harmless for V as z[j,i] will be 0)
        if (i, j) in U:
            sep_same_rev = int(S[j][i])
            sep_diff_rev = int(s[j][i])
            
            model.Add(x[i] >= x[j] + sep_same_rev).OnlyEnforceIf([z[(j, i)], r[(j, i)]])
            model.Add(x[i] >= x[j] + sep_diff_rev).OnlyEnforceIf([z[(j, i)], r[(j, i)].Not()])

            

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
        objective_value = solver.ObjectiveValue()
        return extract_cp_sat_metrics(status, solver, model, airland_instance, objective_value, solver.WallTime() * 1000)
    else:
        return extract_cp_sat_metrics(status, solver, model, airland_instance, None, solver.WallTime() * 1000)

results = ortools_cp_multiple_model("airland8", 1, True) # Try with 2 runways
print(results)
#results = ortools_cp_multiple_model("airland4", 2, True) # Try with 2 runways
#print(results)
