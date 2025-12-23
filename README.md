# saad_project

*Selected problem:* 
Aircraft landing 
https://people.brunel.ac.uk/~mastjjb/jeb/orlib/airlandinfo.html

Aim: 
- Model the problem with MIP and CP
- Compare the results form CP and MIP
- Also calculate the gap of how much we are far from the optimal solution

Before modeling, let's map THE data to mathematical symbols:
$p$: Number of planes.
$E_i, T_i, L_i$: Earliest, Target, and Latest landing times for plane $i$.
$c^{early}_i, c^{late}_i$: Penalty costs per unit of time.
$S_{ij}$: Required separation time if plane $i$ lands before plane $j$.
$x_i$: Decision Variable for the actual landing time of plane $i$.

1. The MIP Model (Mathematical Programming) relies on linear equations. The biggest challenge in MIP for this problem is the "either/or" nature of landing sequences: either plane $i$ lands before $j$, or $j$ lands before $i$.

The Objective Function is to Minimize the total weighted deviation from target times:$$\min \sum_{i=1}^{p} (c^{early}_i \cdot e_i + c^{late}_i \cdot l_i)
$$Where $e_i$ is earliness and $l_i$ is lateness.
Key Constraints:
Time Windows: $E_i \le x_i \le L_i$
Cost Linearization:$x_i = T_i - e_i + l_i$ AND $e_i, l_i \ge 0$
Separation (The Big-M Constraint):To handle the sequence, we introduce a binary variable $z_{ij}$ which is 1 if $i$ lands before $j$, and 0 otherwise.$x_j \ge x_i + S_{ij} - M(1 - z_{ij})$
$x_i \ge x_j + S_{ji} - M(z_{ij})$(Where $M$ is a large constant, e.g., the maximum possible landing time).