///|/ Copyright (c) preFlight 2025+ oozeBot, LLC
///|/
#ifndef slic3r_CADKernel_hpp_
#define slic3r_CADKernel_hpp_

#include "occt_wrapper/OCCTWrapper.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include <string>

namespace Slic3r
{

bool cad_fillet_chamfer(const OCCTBlendRequest &req, indexed_triangle_set &out, std::string &error);

} // namespace Slic3r

#endif
