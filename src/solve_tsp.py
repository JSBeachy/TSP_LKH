import os 
import platform
import subprocess
import math

def calculate_dist(p1,p2):
    return math.sqrt((p1[0]-p2[0])**2 + (p1[1]-p2[1])**2 + (p1[2]-p2[2])**2)

def write_tsp_and_par(points, tsp_path, par_path, tour_path, open_path=False):
    n_real_nodes=len(points)
    
    #Write the .tsp file 
    with open(tsp_path, 'w') as f:
        if not open_path:
            #closed loop with standard EUC_3D
            f.write("NAME : spatial_task\n")
            f.write("TYPE : TSP\n")
            f.write(f"DIMENSION : {n_real_nodes}\n")
            f.write("EDGE_WEIGHT_TYPE : EUC_3D\n")
            f.write("NODE_COORD_SECTION\n")
            for i, (x, y, z) in enumerate(points, 1):
                f.write(f"{i} {x} {y} {z}\n")
            f.write("EOF\n")
        else:
            #open path with distance matrix
            total_nodes = n_real_nodes + 1
            precision = 1000
            f.write("NAME : task_open_path\n")
            f.write("TYPE : TSP\n")
            f.write(f"DIMENSION : {total_nodes}\n")
            f.write("EDGE_WEIGHT_TYPE : EXPLICIT\n")
            f.write("EDGE_WEIGHT_FORMAT : FULL_MATRIX\n")
            f.write("EDGE_WEIGHT_SECTION\n")
            # Generate the edge weight matrix
            for i in range(total_nodes):
                row = []
                for j in range(total_nodes):
                    # If either index is the Dummy Node (the very last index), cost is 0
                    if i == n_real_nodes or j == n_real_nodes:
                        row.append(0)
                    elif i == j:
                        row.append(0)
                    else:
                        dist = calculate_dist(points[i], points[j])
                        row.append(int(round(dist * precision)))
                
                f.write(" ".join(str(val) for val in row) + "\n")
            f.write("EOF\n")

    #Write the .par configuration file
    with open(par_path, 'w') as f:
        f.write(f"PROBLEM_FILE = {tsp_path}\n")
        f.write(f"TOUR_FILE = {tour_path}\n")
        f.write("RUNS = 8\n") #How many times should Alsorithm try and find a better path
        f.write("TRACE_LEVEL = 0\n")

def run_lkh(points, open_path=False):
    script_dir = os.path.dirname(os.path.abspath(__file__))
    tsp_file= os.path.abspath(os.path.join(script_dir, "../data/problem.tsp" ))
    par_file= os.path.abspath(os.path.join(script_dir,"../data/config.par" ))
    tour_file = os.path.abspath(os.path.join(script_dir,"../results/output.tour" ))

    data_dir = os.path.abspath(os.path.join(script_dir, "../data"))
    results_dir = os.path.abspath(os.path.join(script_dir, "../results"))
    os.makedirs(data_dir, exist_ok=True)
    os.makedirs(results_dir, exist_ok=True)
    
    mode = "Open Path" if open_path else "Closed Loop"
    print(f"Generating routing files for: {mode}")
    write_tsp_and_par(points, tsp_file, par_file, tour_file, open_path)

    binary_relative = "../bin/windows/LKH-3.exe" if platform.system() == "Windows" else "../bin/linux/LKH-3.exe"
    binary = os.path.abspath(os.path.join(script_dir, binary_relative))
    
    try:
        print(f"Running LKH via Python on {platform.system()}...")
        subprocess.run([binary, par_file], check=False, stdout=subprocess.DEVNULL, input=b"\n")
        print("Optimization finished. Check results/output.tour")
        route=[]
        with open(tour_file, 'r') as f:
            recording = False
            for line in f:
                line = line.strip()
                if line == "TOUR_SECTION":
                    recording = True
                    continue
                if line == "-1" or line == "EOF":
                    break
                if recording:
                    node_idx=int(line)
                    route.append(node_idx)
        if open_path:
            dummy_node_id = len(points) + 1
            if dummy_node_id in route:
                route.remove(dummy_node_id)
        return route

    except FileNotFoundError:
        print(f"\nERROR: Could not find the executable at {binary}")
        print("Did you place the LKH executable in the correct bin/ folder?")
    except subprocess.CalledProcessError as e:
        print(f"\nERROR: LKH crashed with error code {e.returncode}")


if __name__ == "__main__":

    #Target_Points, can be imported from other data structures, but should be in list form
    nodes=[
        (0.0,0.0,0.0),
        (10.5, 10.1, 5.0),
        (15.2, 15.0, 8.5),
        (5.0, 5.0, 2.0)
    ]
    closed_route = run_lkh(nodes, open_path=False)
    print(f"Final Loop Order: {closed_route}")
    open_route = run_lkh(nodes, open_path=True)
    print(f"Final Path Order: {open_route}")

