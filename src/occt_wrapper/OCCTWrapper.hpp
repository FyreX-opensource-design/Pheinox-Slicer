///|/ Copyright (c) preFlight 2025+ oozeBot, LLC
///|/ Copyright (c) Prusa Research 2022 Lukas Matena @lukasmatena, Tomas Meszaros @tamasmeszaros
///|/
///|/ preFlight is based on PrusaSlicer and released under AGPLv3 or higher
///|/
#ifndef occtwrapper_OCCTWrapper_hpp_
#define occtwrapper_OCCTWrapper_hpp_

#include <array>
#include <string>
#include <vector>
#include <utility>
#include <optional>

struct stl_facet;

namespace Slic3r
{

struct OCCTVolume
{
    std::string volume_name;
    std::vector<stl_facet> facets;
};

struct OCCTResult
{
    std::string error_str;
    std::string warning_str;
    std::string object_name;
    std::vector<OCCTVolume> volumes;
};

using LoadStepFn = bool (*)(const char *path, OCCTResult *occt_result,
                            std::optional<std::pair<double, double>> deflections);

struct OCCTBlendFace
{
    std::array<double, 3> origin{};
    std::array<double, 3> normal{};
    std::vector<std::array<double, 3>> outline;
    bool selected{false};
};

struct OCCTBlendRequest
{
    std::vector<OCCTBlendFace> faces;
    double radius{1.};
    bool chamfer{false};
};

using BlendFn = bool (*)(const OCCTBlendRequest *req, OCCTResult *occt_result);

}; // namespace Slic3r

#endif // occtwrapper_OCCTWrapper_hpp_
