from ortools.sat.python import cp_model
from helper_file import *

def ortools_cp_single_simple(airland_instance):
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)
    Planes = range(num_planes)
    model = cp_model.CpModel()

    # --- Variables ---
    # x[i]: The actual landing time of plane i
    # e[i]: Earliness (how much before target T[i])
    # l[i]: Lateness (how much after target T[i])
    x = {i: model.NewIntVar(int(E[i]), int(L[i]), f"x_{i}") for i in Planes}
    e = {i: model.NewIntVar(0, int(T[i] - E[i]) + 1, f"e_{i}") for i in Planes}
    l = {i: model.NewIntVar(0, int(L[i] - T[i]) + 1, f"l_{i}") for i in Planes}
    
    # z[i, j]: Boolean variable
    # True if plane i lands BEFORE plane j. False otherwise
    z = {(i, j): model.NewBoolVar(f"z_{i}_{j}") for i in Planes for j in Planes if i != j}

    # --- Constraints ---
    
    # 1. Define Earliness and Lateness
    # We use the relation: Actual_Time = Target - Earliness + Lateness
    for i in Planes:
        model.Add(x[i] == int(T[i]) - e[i] + l[i])

    # 2. Sequence and Separation Constraints
    for i in Planes:
        for j in Planes:
            if i < j:
                # Ensure exactly one ordering exists between any pair (i before j OR j before i)
                model.Add(z[(i, j)] + z[(j, i)] == 1)
                
                # Apply separation time ONLY if the specific order is active
                # If z[i,j] is True (i -> j), enforce x[j] >= x[i] + Separation[i][j]
                model.Add(x[j] >= x[i] + int(S[i][j])).OnlyEnforceIf(z[(i, j)])
                
                # If z[j,i] is True (j -> i), enforce x[i] >= x[j] + Separation[j][i]
                model.Add(x[i] >= x[j] + int(S[j][i])).OnlyEnforceIf(z[(j, i)])

    # --- Objective ---
    # Minimize the weighted cost of deviations from the target time
    model.Minimize(sum(int(c_early[i]) * e[i] + int(c_late[i]) * l[i] for i in Planes))
    
    # --- Solve ---
    solver = cp_model.CpSolver()
    solver.parameters.max_time_in_seconds = 60
    status = solver.Solve(model)
    
    obj = solver.ObjectiveValue() if status in [cp_model.OPTIMAL, cp_model.FEASIBLE] else None
    return extract_cp_sat_metrics(status, solver, model, airland_instance, obj, solver.WallTime() * 1000)


def ortools_cp_single_complex(airland_instance, strategy_name="DEFAULT"):
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)
    Planes = range(num_planes)
    model = cp_model.CpModel()

    # --- Variables ---
    x = {i: model.NewIntVar(int(E[i]), int(L[i]), f"x_{i}") for i in Planes}
    e = {i: model.NewIntVar(0, int(T[i] - E[i]) + 1, f"e_{i}") for i in Planes}
    l = {i: model.NewIntVar(0, int(L[i] - T[i]) + 1, f"l_{i}") for i in Planes}
    
    # Position variables: pos[i] = k means plane 'i' is the k-th plane to land
    # This helps strategies like "Position First" to branch on the sequence rather than time
    pos = {i: model.NewIntVar(0, num_planes - 1, f"pos_{i}") for i in Planes}
    
    # --- Global Constraints ---
    # Ensure every plane has a unique landing position (0 to N-1)
    model.AddAllDifferent([pos[i] for i in Planes])
    
    # --- Constraints ---
    
    # 1. Define Earliness/Lateness
    for i in Planes:
        model.Add(x[i] == int(T[i]) - e[i] + l[i])
    
    # 2. Linking Position to Landing Time and Separation
    for i in Planes:
        for j in Planes:
            if i < j:
                # Create a boolean 'i_before_j' that is True if pos[i] < pos[j]
                i_before_j = model.NewBoolVar(f"order_{i}_{j}")
                
                # Link the boolean variable to the position variables
                model.Add(pos[i] < pos[j]).OnlyEnforceIf(i_before_j)
                model.Add(pos[i] > pos[j]).OnlyEnforceIf(i_before_j.Not())
                
                # Apply separation based on the boolean order variable
                model.Add(x[j] >= x[i] + int(S[i][j])).OnlyEnforceIf(i_before_j)
                model.Add(x[i] >= x[j] + int(S[j][i])).OnlyEnforceIf(i_before_j.Not())
    

    # --- Objective ---
    # Minimize the weighted cost of deviations from the target time
    model.Minimize(sum(int(c_early[i]) * e[i] + int(c_late[i]) * l[i] for i in Planes))
    
    # --- Search Strategy ---
    # Apply the user-selected heuristic to guide the solver's branching decisions
    _apply_search_strategy_complex(model, x, pos, E, T, L, c_early, c_late, Planes, strategy_name)
    
    # --- Solve ---
    solver = cp_model.CpSolver()
    solver.parameters.max_time_in_seconds = 60
    status = solver.Solve(model)
    
    obj = solver.ObjectiveValue() if status in [cp_model.OPTIMAL, cp_model.FEASIBLE] else None
    metrics = extract_cp_sat_metrics(status, solver, model, airland_instance, obj, solver.WallTime() * 1000)
    metrics["strategy"] = strategy_name
    return metrics


def _apply_search_strategy_complex(model, x, pos, E, T, L, c_early, c_late, Planes, strategy_name):
    # DEFAULT:
    # Use OR-Tools' internal advanced heuristics
    if strategy_name == "DEFAULT":
        return
    
    # EARLIEST_FIRST:
    # Logic: Prioritize planes that become available earliest
    # Why: Reduces the search space by fixing the "start" of the schedule first
    elif strategy_name == "EARLIEST_FIRST":
        sorted_planes = sorted(Planes, key=lambda i: E[i])
        x_vars = [x[i] for i in sorted_planes]
        model.AddDecisionStrategy(
            x_vars,
            cp_model.CHOOSE_FIRST,      # Pick variables in the sorted order (E[i] ascending)
            cp_model.SELECT_MIN_VALUE   # Try the smallest possible time first
        )
    
    # LATEST_FIRST:
    # Logic: Prioritize planes that have the latest deadline
    # Why: Sometimes working backwards from the end of the schedule helps resolve bottlenecks
    elif strategy_name == "LATEST_FIRST":
        sorted_planes = sorted(Planes, key=lambda i: L[i], reverse=True)
        x_vars = [x[i] for i in sorted_planes]
        model.AddDecisionStrategy(
            x_vars,
            cp_model.CHOOSE_FIRST,      # Pick variables in the sorted order (L[i] descending)
            cp_model.SELECT_MAX_VALUE   # Try the largest possible time first
        )
    
    # SMALLEST_WINDOW:
    # Logic: Prioritize planes with the tightest time windows (L[i] - E[i])
    # Why: These are the "hardest" planes to schedule. Fixing them first prevents conflicts later
    elif strategy_name == "SMALLEST_WINDOW":
        sorted_planes = sorted(Planes, key=lambda i: L[i] - E[i])
        x_vars = [x[i] for i in sorted_planes]
        model.AddDecisionStrategy(
            x_vars,
            cp_model.CHOOSE_FIRST,      # Pick variables with tightest windows first
            cp_model.SELECT_MIN_VALUE   # Try earliest time
        )
    
    # HIGHEST_COST:
    # Logic: Prioritize planes that are expensive to delay (high penalty costs)
    # Why: Greedily tries to satisfy the most "VIP" planes to keep the objective function low
    elif strategy_name == "HIGHEST_COST":
        sorted_planes = sorted(Planes, key=lambda i: c_early[i] + c_late[i], reverse=True)
        x_vars = [x[i] for i in sorted_planes]
        model.AddDecisionStrategy(
            x_vars,
            cp_model.CHOOSE_FIRST,
            cp_model.SELECT_MIN_VALUE
        )
    
    # TARGET_TIME:
    # Logic: Use "Hints" to suggest the solver tries setting x[i] = Target[i] initially
    # Why: This is the ideal zero-cost solution
    elif strategy_name == "TARGET_TIME":
        for i in Planes:
            model.AddHint(x[i], int(T[i]))
        
        # After hints, use Min Domain to pick variables with fewest remaining options
        model.AddDecisionStrategy(
            [x[i] for i in Planes],
            cp_model.CHOOSE_MIN_DOMAIN_SIZE,
            cp_model.SELECT_MIN_VALUE
        )
    
    # POSITION_FIRST:
    # Logic: Branch on the 'pos' variables (sequence) BEFORE branching on 'x' (time)
    # Why: Deciding the ORDER of planes is often the root decision, exact times follow from the order
    elif strategy_name == "POSITION_FIRST":
        model.AddDecisionStrategy(
            [pos[i] for i in Planes],
            cp_model.CHOOSE_MIN_DOMAIN_SIZE, # Pick the position variable that is most constrained
            cp_model.SELECT_MIN_VALUE        # Try assigning position 0, then 1, etc
        )

        # Fallback to choosing times if positions are fixed
        model.AddDecisionStrategy(
            [x[i] for i in Planes],
            cp_model.CHOOSE_MIN_DOMAIN_SIZE,
            cp_model.SELECT_MIN_VALUE
        )

    else:
        raise ValueError(f"Unknown strategy: {strategy_name}")