def convert_to_dat(input_file, output_file):
    import os
    import math
    # Create output directory if it doesn't exist
    output_dir = os.path.dirname(output_file)
    if output_dir and not os.path.exists(output_dir):
        os.makedirs(output_dir)
    
    with open(input_file, 'r') as f:
        content = f.read().split()

    idx = 0
    num_planes = int(content[idx])
    freeze_time = int(content[idx+1])
    idx += 2

    earliest, target, latest = [], [], []
    c_early, c_late = [], []
    separation_matrix = []
    separation_matrix2 = []

    for i in range(num_planes):
        # Parse plane info
        # Skip appearance time (content[idx])
        earliest.append(content[idx+1])
        target.append(content[idx+2])
        latest.append(content[idx+3])
        c_early.append(content[idx+4])
        c_late.append(content[idx+5])
        idx += 6
        
        # Parse separation times for this plane
        row = []
        row2 = []
        for j in range(num_planes):
            row.append(content[idx])
            row2.append(math.ceil(int(content[idx])/3))
            idx += 1
        separation_matrix.append(row)
        separation_matrix2.append(row2)

    # Write to .dat format
    with open(output_file, 'w') as f:
        f.write(f"num_planes = {num_planes};\n")
        f.write(f"freeze_time = {freeze_time};\n\n")
        f.write(f"E = [{', '.join(earliest)}];\n")
        f.write(f"T = [{', '.join(target)}];\n")
        f.write(f"L = [{', '.join(latest)}];\n")
        f.write(f"c_early = [{', '.join(c_early)}];\n")
        f.write(f"c_late = [{', '.join(c_late)}];\n\n")
        
        # Format the 2D Matrix
        f.write("S = [\n")
        for row in separation_matrix:
            f.write(f"  [{', '.join(row)}],\n")
        f.write("];\n")


        # Format the 2D Matrix
        f.write("s = [\n")
        for row in separation_matrix2:
            f.write(f"  [{', '.join(map(str, row))}],\n")
        f.write("];\n")

if __name__ == "__main__":
    for i in range(1,14):
        input_filename = f"data/airland{i}.txt"
        #output_filename = f"SAAD/airland{i}.dat" # For dat
        output_filename = f"data_dat/airland{i}_multiple.py" # For py
        convert_to_dat(input_filename, output_filename)