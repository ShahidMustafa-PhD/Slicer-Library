#ifndef SLIC3R_TMF_H
#define SLIC3R_TMF_H

#include "../IO.hpp"
#include "MeshIO.hpp"

namespace Slic3r { namespace IO {

// Thread-safe, zero-temp-file 3MF OPC reader/writer entry points
bool readTmfModel(const std::string& utf8_path, Model& out_model, MeshIOContext& ctx);
bool writeTmfModel(const Model& model, const std::string& temp_utf8_path, MeshIOContext& ctx);

} } // namespace Slic3r::IO

#endif // SLIC3R_TMF_H
