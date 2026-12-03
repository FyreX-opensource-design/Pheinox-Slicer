///|/ Copyright (c) preFlight 2025+ oozeBot, LLC
///|/
#include "CADKernel.hpp"
#include "occt_wrapper/OCCTWrapper.hpp"

#include <boost/dll/runtime_symbol_info.hpp>
#include <boost/filesystem.hpp>

#ifdef _WIN32
#include <windows.h>
#else
#include <occt_wrapper/OCCTWrapper.hpp>
#endif

namespace Slic3r
{

#ifndef _WIN32
extern "C" bool occt_blend_internal(const OCCTBlendRequest *req, OCCTResult *res);
#endif

static BlendFn get_blend_fn()
{
    static BlendFn blend_fn = nullptr;
    if (blend_fn)
        return blend_fn;
#ifdef _WIN32
    auto libpath = boost::dll::program_location().parent_path() / "OCCTWrapper.dll";
    HMODULE module = LoadLibraryW(libpath.wstring().c_str());
    if (module == NULL)
        return nullptr;
    FARPROC farproc = GetProcAddress(module, "occt_blend_internal");
    if (!farproc)
        return nullptr;
    blend_fn = reinterpret_cast<BlendFn>(farproc);
#else
    blend_fn = &occt_blend_internal;
#endif
    return blend_fn;
}

bool cad_fillet_chamfer(const OCCTBlendRequest &req, indexed_triangle_set &out, std::string &error)
{
    out.clear();
    BlendFn fn = get_blend_fn();
    if (!fn)
    {
        error = "OpenCASCADE is not available.";
        return false;
    }
    OCCTResult res;
    if (!fn(&req, &res))
    {
        error = res.error_str.empty() ? "Fillet/chamfer failed." : res.error_str;
        return false;
    }
    TriangleMesh mesh;
    for (OCCTVolume &vol : res.volumes)
    {
        if (vol.facets.empty())
            continue;
        TriangleMesh part;
        part.from_facets(std::move(vol.facets));
        if (mesh.empty())
            mesh = std::move(part);
        else
            mesh.merge(part);
    }
    if (mesh.empty())
    {
        error = "The fillet produced an empty solid.";
        return false;
    }
    out = std::move(mesh.its);
    return true;
}

} // namespace Slic3r
