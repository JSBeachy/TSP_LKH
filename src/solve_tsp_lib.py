import math
import os
import platform
import lkh
import tsplib95

class RouteOptimizer:
    def __init__(self, bin_folder="../bin"):
        #Initialize optimizer and automatically detects the correct executable based on OS
            
        script_dir = os.path.dirname(os.path.abspath(__file__))
        
        if platform.system() == "Windows":
            binary_rel = os.path.join(bin_folder, "windows", "LKH-3.exe")
        else:
            binary_rel = os.path.join(bin_folder, "linux", "LKH")
            
        self.solver_path = os.path.abspath(os.path.join(script_dir, binary_rel))
        
        if not os.path.exists(self.solver_path):
            raise FileNotFoundError(f"CRITICAL: LKH executable not found at {self.solver_path}")
    
    @staticmethod
    def _calculate_distance(p1, p2):
        #Standard 3D Euclidean distance
        return math.sqrt((p1[0]-p2[0])**2 + (p1[1]-p2[1])**2 + (p1[2]-p2[2])**2)

    def solve(self, points, open_path=False):
        n_real_nodes = len(points)
        
        if not open_path:
            # --- CLOSED LOOP (EUC_3D) ---
            # tsplib95 allows us to build the problem programmatically
            problem = tsplib95.models.StandardProblem()
            problem.name = 'Wire_Sorting_Loop'
            problem.type = 'TSP'
            problem.dimension = n_real_nodes
            problem.edge_weight_type = 'EUC_3D'
            
            # Add nodes as a dictionary: {1: (x,y,z), 2: (x,y,z)...}
            problem.node_coords = {i+1: points[i] for i in range(n_real_nodes)}
            
        else:
            # --- OPEN PATH (Explicit Matrix + Dummy Node) ---
            problem = tsplib95.models.StandardProblem()
            problem.name = 'Wire_Sorting_Open_Path'
            problem.type = 'TSP'
            problem.dimension = n_real_nodes + 1
            problem.edge_weight_type = 'EXPLICIT'
            problem.edge_weight_format = 'FULL_MATRIX'
            
            precision = 1000
            matrix = []
            
            # Build the 2D array
            for i in range(problem.dimension):
                row = []
                for j in range(problem.dimension):
                    # Dummy node or self-connection = 0 cost
                    if i == n_real_nodes or j == n_real_nodes or i == j:
                        row.append(0)
                    else:
                        dist = self._calculate_distance(points[i], points[j])
                        row.append(int(round(dist * precision)))
                matrix.append(row)
                
            problem.edge_weights = matrix  
        
        # --- EXECUTE LKH --- (lkh lib handles temp .tsp and .par files)
        print(f"Optimizing {n_real_nodes} targets using LKH...")
        try:
            route = lkh.solve(self.solver_path, problem=problem, max_trials=1, runs=1)
            best_route = route[0] 
        except Exception as e:
            print(f"Optimization failed: {e}")
            return []

        # Strip the dummy node if we requested an open path
        if open_path:
            dummy_node_id = problem.dimension
            if dummy_node_id in best_route:
                best_route.remove(dummy_node_id)
                
        return best_route
    
if __name__ == "__main__":
    # 1. Instantiate the optimizer once when the robot boots up
    optimizer = RouteOptimizer()
    
    # 2. These would come from your 2D webcam/visual servoing pipeline
    target_wires = [
        (0.0, 0.0, 0.0),    # Node 1
        (10.5, 22.1, 5.0),  # Node 2
        (15.2, 10.0, 8.5),  # Node 3
        (5.0, 5.0, 2.0)     # Node 4
    ]
    
    # 3. Request the path you need
    print("\n[Mode: Return to Start]")
    loop_sequence = optimizer.solve(target_wires, open_path=False)
    print(f"Execute order: {loop_sequence}")
    
    print("\n[Mode: Finish at Last Wire]")
    path_sequence = optimizer.solve(target_wires, open_path=True)
    print(f"Execute order: {path_sequence}")
