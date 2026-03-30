#include <iostream>
#include <vector>
#include <string>
#include <fstream>
#include <cmath>
#include <cstdlib>
#include <algorithm>

#ifdef _WIN32
    const std::string LKH_BINARY = "bin\\windows\\LKH.exe";
    const std::string SILENT_EXECUTION = " > NUL 2>&1";
#elif __linux__
    const std::string LKH_BINARY = "bin/linux/LKH";
    const std::string SILENT_EXECUTION = " > /dev/null 2>&1";
#else
    #error "OS not supported!"
#endif
