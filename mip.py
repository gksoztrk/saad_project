from docplex.mp.model import Model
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

def mip_model(airland_instance):
    # Load data
    num_planes, freeze_time, E, T, L, c_early, c_late, S = load_data(airland_instance)
    Planes = range(num_planes)
    #TODO use a proper big M value, as described in the paper
    M = 10000 

    mdl = Model(name=f"MIP_{airland_instance}")

    # Variables
    #TODO test if changing x to continuous improves performance: DONE
    x = mdl.continuous_var_dict(Planes, lb=0, name="x")
    e = mdl.continuous_var_dict(Planes, lb=0, name="e")
    l = mdl.continuous_var_dict(Planes, lb=0, name="l")
    z = {(i, j): mdl.binary_var(name=f"z_{i}_{j}") for i in Planes for j in Planes if i != j}

    # Objective
    mdl.minimize(mdl.sum(c_early[i] * e[i] + c_late[i] * l[i] for i in Planes))

    # Constraints
    for i in Planes:
        mdl.add_constraint(x[i] >= E[i])
        mdl.add_constraint(x[i] <= L[i])
        #TODO test if adding equations 14, 15, 16 and 17 of the paper improves performance
        mdl.add_constraint(x[i] == T[i] - e[i] + l[i])

    for i in Planes:
        for j in Planes:
            if i < j:
                #TODO refactor this constraint to 3 sub constraints
                mdl.add_constraint(z[i, j] + z[j, i] == 1)
                mdl.add_constraint(x[j] >= x[i] + S[i][j] - M * (1 - z[i, j]))
                mdl.add_constraint(x[i] >= x[j] + S[j][i] - M * (1 - z[j, i]))

    # Solve
    solution = mdl.solve(log_output=False, TimeLimit=60) # Set to True for debugging

    if solution:
        solution = mdl.solve(log_output=False)
        details = mdl.solve_details

        if solution:
            return {
                "instance": airland_instance,
                "status": details.status,
                "objective": solution.objective_value,
                "solve_time": details.time,
                "gap": details.mip_relative_gap,
                "nodes": details.nb_nodes_processed,
                "iterations": details.nb_iterations,
                "variables": mdl.number_of_variables,
                "constraints": mdl.number_of_constraints,
                "is_optimal": (details.status == "integer optimal, tolerance" or details.status == "optimal")
         }
    else:
        return {"instance": airland_instance, "status": "Infeasible"}

results = mip_model("airland4")
print(f"Solved {results['instance']} in {results['solve_time']:.2f}s. Cost: {results['objective']}")
