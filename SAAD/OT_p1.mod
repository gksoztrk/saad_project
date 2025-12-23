/*********************************************
 * OPL 12.6.2.0 Model
 * Author: lgrrf_000
 * Creation Date: 6 Mar 2019 at 11:57:34
 *********************************************/

//Sets:
{string} Products = ...;
{string} Resources = ...;

//tuple Product{
//	string name;
//	float demand;
//	float insideCost;
//	float outisdeCost;
//}
//{Product} products = ...;

//Parameters:
float Consumption[Products][Resources] = ...;
float Demand[Products] = ...;
float Capacity[Resources] = ...;
float InsideCost[Products] = ...;
float OutsideCost[Products] = ...;

//Decision variables:
dvar float+ Inside[Products];
dvar float+ Outside[Products];

//dvar float+ inside[products];
//dvar float+ outside[products];

dexpr float TotalInCost = sum(p in Products) (InsideCost[p] * Inside[p]);
dexpr float TotalOutCost = sum(p in Products) (OutsideCost[p] * Outside[p]);

//Objective:
minimize TotalInCost + TotalOutCost;

subject to{

	forall (r in Resources)
	  CT_capacity:
	  sum(p in Products) Consumption[p][r] * Inside[p] <= Capacity[r];
	  
	forall (p in Products)
	  CT_demand:
	  Inside[p] + Outside[p] >= Demand[p];
	  
//	forall (p in products)
//	  CT_demand2:
//	   inside[p] + outside[p] >= p.demand;

}


main {
	thisOplModel.generate();
	var mod = thisOplModel;
	var capGold = mod.Capacity["gold"];
	for (var i = 1; i <= 3; ++i) {
		writeln("Solve with capGold = ",capGold);	
		if (cplex.solve()) {
			var obj = cplex.getObjValue();
			writeln("OBJ = ", obj);
		}
		else {
			writeln("No solution");
		}
		capGold++;
		thisOplModel.CT_capacity["gold"].UB = capGold;
	}
}