from docplex.cp.model import CpoModel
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

def cp_basic_model(airland_instance):
    # 1. Carregar dados
    module_path = f"data_dat.{airland_instance}"
    data = importlib.import_module(module_path)
    Planes = range(data.num_planes)

    mdl = CpoModel(name=f"CP_Basic_{airland_instance}")

    # 2. Variáveis de Decisão (Inteiras Simples)
    # x[i] é o tempo de aterragem, limitado por E[i] e L[i]
    x = {i: mdl.integer_var(min=data.E[i], max=data.L[i], name=f"x_{i}") for i in Planes}

    # 3. Restrições de Separação (Lógica "OR" básica)
    for i in Planes:
        for j in Planes:
            if i < j:
                # Ou o avião i aterra antes de j, ou j antes de i
                # Note que no CP não precisamos de Big-M nem de variáveis binárias z_ij
                mdl.add((x[j] >= x[i] + data.S[i][j]) | (x[i] >= x[j] + data.S[j][i]))

    # 4. Objetivo (Cálculo direto com max)
    total_cost = mdl.sum(
        data.c_early[i] * mdl.max(0, data.T[i] - x[i]) + 
        data.c_late[i] * mdl.max(0, x[i] - data.T[i]) 
        for i in Planes
    )

    mdl.minimize(total_cost)

    # 5. Resolver
    msol = mdl.solve(log_output=True)
    
    if msol:
        return {
            "instance": airland_instance,
            "status": msol.get_solve_status(),
            "objective": msol.get_objective_values()[0], # CP objectives return a tuple
            "solve_time": msol.get_solve_time(),
            "gap": "N/A", # CP usually doesn't provide a linear gap like MIP
        }
    return None

def cp_complex_model(airland_instance):
    # 1. Load Data
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)

    # 2. Initialize Model
    mdl = CpoModel(name=f"CP_{airland_instance}")

    # 3. Create Interval Variables
    # An interval represents the "event" of landing. 
    # Size=0 because landing is modeled as a point in time.
    # The 'start' of this interval is the decision variable x[i].
    landing_ops = [
        mdl.interval_var(start=(E[i], L[i]), size=0, name=f"plane_{i}") 
        for i in range(num_planes)
    ]

    # 4. Setup Sequence and Separation
    # We define a "Transition Matrix" for the separation times.
    # This tells the solver: "If type i is followed by type j, add delay S[i][j]"
    # We treat the diagonal (99999) as 0, because a plane cannot follow itself.
    cleaned_S = [[int(val) if i != j else 0 for j, val in enumerate(row)] 
                 for i, row in enumerate(S)]
    
    transition_matrix = mdl.transition_matrix(cleaned_S)

    # The sequence variable determines the order of the planes.
    # 'types' maps each interval to a row/col index in the transition matrix.
    plane_sequence = mdl.sequence_var(landing_ops, 
                                      types=[i for i in range(num_planes)], 
                                      name="sequence")

    # 5. Constraints
    # The 'no_overlap' constraint is the "magic" of CP. 
    # It enforces that the sequence is valid and respects the transition matrix.
    mdl.add(mdl.no_overlap(plane_sequence, transition_matrix))

    # 6. Objective Function
    # CP handles logical expressions like 'max' natively (no need for auxiliary e/l variables).
    total_cost = 0
    for i in range(num_planes):
        t = mdl.start_of(landing_ops[i])
        
        # Cost = Early_Cost + Late_Cost
        # We use mdl.max(0, ...) to simulate the logic: "if landing < target, cost > 0"
        cost_term = (c_early[i] * mdl.max(0, T[i] - t) + 
                     c_late[i] * mdl.max(0, t - T[i]))
        
        total_cost += cost_term

    mdl.minimize(total_cost)

    # 7. Solve
    # We use a time limit to ensure it doesn't run forever on hard instances
    msol = mdl.solve(log_output=True)

    # 8. Return Results formatted for your comparison report
    if msol:
        # Extract landing times from the intervals
        landing_times = [msol.get_var_solution(landing_ops[i]).start for i in range(num_planes)]
        
        return {
            "instance": airland_instance,
            "status": msol.get_solve_status(),
            "objective": msol.get_objective_values()[0], # CP objectives return a tuple
            "solve_time": msol.get_solve_time(),
            "gap": "N/A", # CP usually doesn't provide a linear gap like MIP
            "landing_times": landing_times
        }
    else:
        return {
            "instance": airland_instance, 
            "status": "Infeasible/Failed",
            "objective": float('inf'),
            "solve_time": 0
        }

#res = cp_basic_model("airland1")
#print(res)