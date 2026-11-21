
#ifndef PATH_TRACER_HIERARCHY_HPP
#define PATH_TRACER_HIERARCHY_HPP


#include <vector>
#include <nlohmann/json.hpp>
#include "config.hpp"
#include <fstream>

namespace pathtracer{


    struct VisualizableCell {
        std::vector<real> min;
        std::vector<real> max;
        real value;
    };


    using VisualizableData = std::vector<VisualizableCell>;


    inline bool serialize(const VisualizableData& data, 
        const std::string& filename) {

        nlohmann::json json;

        json["cells"] = nlohmann::json::array();

        for (const VisualizableCell& cell : data) {
            json["cells"].push_back({
                {"min", cell.min},
                {"max", cell.max},
                {"value", cell.value}
            });
        }

        std::ofstream file(filename);
        if (!file) {
            return false;
        }

        file << json.dump(2);
        return file.good();
    }
    
}


#endif