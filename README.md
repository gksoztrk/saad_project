# saad_project

*Selected problem:* 
Aircraft landing - Group 3. 
https://people.brunel.ac.uk/~mastjjb/jeb/orlib/airlandinfo.html

Aim: 
- Model the problem with MIP and CP
- Compare the results form CP and MIP
- Also calculate the gap of how much we are far from the optimal solution

# Comparative Analysis of Mixed-integer Programming and Constraint Programming on Aircraft Landing Problem

## Repository files

Data can be found in the "data" folder as a series of .txt files.

The code for the models is organized in the following files:

- mip_ortools.py - code for MIP single runway model
- mip_ortools_multiple.py - code for MIP multiple runway model
- cp_ortools.py - code for CP single runway simple and complex models
- cp_ortools_multiple.py - code for CP multiple runway model
- data_transformation.py - to transform the .txt data to .py
- run_experiments.py - to run the algorithms consequatively on different instances
- helper_file.py - for better outputs
  
Results for all the runs can be found in the "results" folder as csv.

## Code execution

1) Import ORTools (pip install ortools)
2) Run the the data_tarnsform.py to get the data in the rigth format.
3) Run the run_experiments.py to run the algorithms on all instances.
