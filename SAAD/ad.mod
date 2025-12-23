/*********************************************
 * OPL 22.1.1.0 Model
 * Author: costi
 * Creation Date: 23/12/2025 at 10:18:44
 *********************************************/
//Sets:
// Parameters
int num_planes = ...;
int freeze_time = ...;
range Planes = 1..num_planes;

int E[Planes] = ...;
int T[Planes] = ...;
int L[Planes] = ...;
float c_early[Planes] = ...;
float c_late[Planes] = ...;
int S[Planes][Planes] = ...;

// Big-M constant (should be larger than the latest possible landing time)
int M = 10000; 

// Decision Variables
dvar int+ x[Planes];             // Actual landing time
dvar float+ e[Planes];           // Earliness (landing before target)
dvar float+ l[Planes];           // Lateness (landing after target)
dvar boolean z[Planes][Planes];  // 1 if plane i lands before plane j, 0 otherwise

// Objective Function: Minimize total penalty costs
dexpr float totalDelay = sum(i in Planes) (c_early[i] * e[i] + c_late[i] * l[i]);
minimize totalDelay;
subject to {
  
  // 1. Time Window Constraints
  forall(i in Planes) {
    x[i] >= E[i];
    x[i] <= L[i];
  }

  // 2. Cost Calculation (Linearization of Absolute Difference)
  forall(i in Planes) {
    x[i] == T[i] - e[i] + l[i];
  }

  // 3. Separation and Sequencing Constraints
  forall(i, j in Planes : i < j) {
    // Either i lands before j, or j lands before i
    z[i][j] + z[j][i] == 1;
    
    // If i lands before j (z[ij]=1), separation S[i][j] must be respected.
    // If z[ij]=0, the constraint is relaxed by Big-M.
    x[j] >= x[i] + S[i][j] - M * (1 - z[i][j]);
    
    // If j lands before i (z[ji]=1), separation S[j][i] must be respected.
    x[i] >= x[j] + S[j][i] - M * (1 - z[j][i]);
  }
}execute {
  writeln("total delay = " + totalDelay);
}
