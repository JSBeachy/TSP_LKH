#include <iostream>
#include <vector>
#include <string>
#include <fstream>
#include <cmath>
#include <cstdlib>
#include <algorithm>

#ifdef _WIN32
    const std::string LKH_BINARY = "bin\\windows\\LKH-3.exe";
    const std::string SILENT_EXECUTION = " > NUL 2>&1";
#elif __linux__
    const std::string LKH_BINARY = "bin/linux/LKH";
    const std::string SILENT_EXECUTION = " > /dev/null 2>&1";
#else
    #error "OS not supported!"
#endif

struct Point3D {
    double x,y,z;
};

int calculateDistance(const Point3D& p1, const Point3D& p2){
    double dist = std::sqrt(std::pow(p1.x-p2.x,2)+
                            std::pow(p1.y-p2.y,2)+
                            std::pow(p1.z-p2.z,2));
    return static_cast<int>(std::round(dist *1000.0));
}

void generateFiles(const std::vector<Point3D>& points, const std::string& tsp_path, const std::string& par_path, const std::string& tour_path, bool open_path) {
    int n_real_nodes = points.size();
    std::ofstream tsp_file(tsp_path);
    if (!open_path){
        //Closed loop (standard Euc_3d)
        tsp_file << "NAME : task_closed_loop\n";
        tsp_file << "TYPE : TSP\n";
        tsp_file << "DIMENSION : " << n_real_nodes << "\n";
        tsp_file << "EDGE_WEIGHT_TYPE : EUC_3D\n";
        tsp_file << "NODE_COORD_SECTION\n";
        for (int i = 0; i < n_real_nodes; ++i) {
            tsp_file << (i + 1) << " " << points[i].x << " " << points[i].y << " " << points[i].z << "\n";
        }
        tsp_file << "EOF\n";
    } else{
        //Open path (explicit matrix with dummy node)
        int total_nodes = n_real_nodes + 1;
        tsp_file << "NAME : task_open_path\n";
        tsp_file << "TYPE : TSP\n";
        tsp_file << "DIMENSION : " << total_nodes << "\n";
        tsp_file << "EDGE_WEIGHT_TYPE : EXPLICIT\n";
        tsp_file << "EDGE_WEIGHT_FORMAT : FULL_MATRIX\n";
        tsp_file << "EDGE_WEIGHT_SECTION\n";    
        
        for (int i=0; i<total_nodes; ++i){
            for (int j=0; j<total_nodes; ++j){
                if (i== n_real_nodes || j == n_real_nodes || i==j){
                    tsp_file << "0 ";
                } else{
                    tsp_file << calculateDistance(points[i], points[j]) << " "; 
                }
            }
            tsp_file <<"\n";
        }
        tsp_file << "EOF\n";
    }
    tsp_file.close();


    //.par configuration file
    std::ofstream par_file(par_path);
    par_file << "PROBLEM_FILE = " << tsp_path << "\n";
    par_file << "TOUR_FILE = " << tour_path << "\n";
    par_file << "RUNS = 1\n";
    par_file << "TRACE_LEVEL = 0\n"; 
    par_file.close();
}


std::vector<int> solveTrajectory(const std::vector<Point3D>& points, bool open_path){
    // Relative paths assuming the executable is run from the root 'tsp_project' folder
    std::string tsp_file = "data/problem.tsp";
    std::string par_file = "data/config.par";
    std::string tour_file = "results/output.tour";

    generateFiles(points, tsp_file, par_file, tour_file, open_path);

    std::string command = LKH_BINARY+" "+ par_file+SILENT_EXECUTION;
    int result = std::system(command.c_str());
    if (result!=0){
        std::cerr << "ERROR: LKH Solver failed." << std::endl;
        return{};
    }

    // Parse Results
    std::vector<int> route;
    std::ifstream tour_in(tour_file);
    std::string line;
    bool recording = false;

    if (!tour_in.is_open()) return route;

    while (std::getline(tour_in, line)){
        // CRITICAL for cross-platform shared drives: Remove hidden Windows carriage returns (\r)
        line.erase(std::remove(line.begin(), line.end(), '\r'), line.end());
        
        if (line == "TOUR_SECTION") {
            recording = true;
            continue;
        }
        if (line == "-1" || line == "EOF") {
            break;
        }
        if (recording) {
            route.push_back(std::stoi(line));
        }
    }
    //strip dummy node
    if (open_path) {
        int dummy_node_id = points.size() + 1;
        route.erase(std::remove(route.begin(), route.end(), dummy_node_id), route.end());
    }
    return route;
}

int main() {
    std::vector<Point3D> target_wires = {
        {0.0, 0.0, 0.0},    // Node 1
        {10.5, 22.1, 5.0},  // Node 2
        {15.2, 10.0, 8.5},  // Node 3
        {5.0, 5.0, 2.0}     // Node 4
    };

    std::cout << "\n--- TEST 1: Returning to Start (Closed Loop) ---" << std::endl;
    std::vector<int> closed_route = solveTrajectory(target_wires, false);
    std::cout << "Final Loop Order: ";
    for (int n : closed_route) std::cout << n << " ";
    std::cout << "\n";

    std::cout << "\n--- TEST 2: Finishing at Last Target (Open Path) ---" << std::endl;
    std::vector<int> open_route = solveTrajectory(target_wires, true);
    std::cout << "Final Path Order: ";
    for (int n : open_route) std::cout << n << " ";
    std::cout << "\n\n";

    return 0;
}
