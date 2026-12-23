#include "scanSegments.hpp"
#include "ExportMarcSlice.hpp"
#include <iostream>

namespace Marc {

scanSegments::scanSegments(Slic3r::PrintObject* printObject, const SlmConfig& config)
    : m_object(printObject), m_cfg(config) {}

void scanSegments::segment_all()
{
    if (!m_object) {
        std::cerr << "scanSegments: null PrintObject" << std::endl;
        return;
    }

    // Process model layers
    for (const Slic3r::Layer* layer : m_object->layers) {
        segment_layer(layer);
    }

    // Process support layers as ExternalSupports
    for (const Slic3r::SupportLayer* s : m_object->support_layers) {
        segment_support_layer(s);
    }
}

void scanSegments::segment_layer(const Slic3r::Layer* layer)
{
    if (!layer) return;
    segment_layer_regions(layer->regions);
}

void scanSegments::segment_layer_regions(const Slic3r::LayerRegionPtrs& regions)
{
    for (Slic3r::LayerRegion* region : regions) {
        if (!region) continue;
        segment_hatches_region(region);

        if (region->support_3d_generated) {
            // Route 3D support border contours (SupportContourVolume) & micro-tip exposures (PointSequence),
            // respecting support_scan_first relative to part contours and thin fills.
            if (m_cfg.support_scan_first) {
                segment_3d_support_polylines_region(region);
                segment_perimeters_region(region);
                segment_fills_region(region);
            } else {
                segment_perimeters_region(region);
                segment_fills_region(region);
                segment_3d_support_polylines_region(region);
            }
        } else {
            // 100% baseline execution path when 3D support mesh pipeline is not active on this region
            segment_perimeters_region(region);
            segment_fills_region(region);
            segment_support_surfaces_region(region);
        }
    }
}

void scanSegments::segment_hatches_region(Slic3r::LayerRegion* region)
{
    // Legacy 2D support fallback: generate hatches for 2D support_surfaces if not already built.
    // Skipped when support_3d_generated is true because SupportScanStrategy already produced
    // dedicated support hatches (or intentionally omitted hatches on micro-tips).
    if (!region->support_3d_generated && !region->support_surfaces.surfaces.empty()) {
        bool has_support_hatches = false;
        for (const Slic3r::SlmHatch& h : region->hatches) {
            if ((h.surface_type & Slic3r::stSupport) != 0) {
                has_support_hatches = true;
                break;
            }
        }
        if (!has_support_hatches) {
            region->make_support_hatches();
        }
    }

    if (region->hatches.empty()) return;

    // When 3D mesh supports and support_scan_first are active, emit SupportHatch segments
    // ahead of part CoreNormalHatch / CoreOverhangHatch segments so supports are melted first.
    if (region->support_3d_generated && m_cfg.support_scan_first) {
        for (const Slic3r::SlmHatch& h : region->hatches) {
            if ((h.surface_type & Slic3r::stSupport) == 0) continue;
            Marc::ScanSegmentHatch seg;
            seg.hatches = h.lines();
            seg.type = Marc::SupportHatch;
            region->segment_hatches_.push_back(std::move(seg));
        }
        for (const Slic3r::SlmHatch& h : region->hatches) {
            if ((h.surface_type & Slic3r::stSupport) != 0) continue;
            Marc::ScanSegmentHatch seg;
            seg.hatches = h.lines();
            seg.type = ((h.surface_type & Slic3r::stBridge) != 0)
                ? Marc::CoreOverhangHatch
                : Marc::CoreNormalHatch;
            region->segment_hatches_.push_back(std::move(seg));
        }
        return;
    }

    // Default / baseline ordering
    for (const Slic3r::SlmHatch& h : region->hatches) {
        Marc::ScanSegmentHatch seg;
        seg.hatches = h.lines();
        // Map surface type to thermal segment category for hatches
        if ((h.surface_type & Slic3r::stSupport) != 0) {
            seg.type = Marc::SupportHatch;
        } else if ((h.surface_type & Slic3r::stBridge) != 0) {
            seg.type = Marc::CoreOverhangHatch;
        } else {
            seg.type = Marc::CoreNormalHatch;
        }
        region->segment_hatches_.push_back(std::move(seg));
    }
}

void scanSegments::collect_extrusion_entity(const Slic3r::ExtrusionEntity* entity,
                                            Slic3r::LayerRegion* region,
                                            bool override_type,
                                            Marc::ThermalSegmentType forced_type)
{
    if (!entity || !region) return;

    if (const Slic3r::ExtrusionPath* path = dynamic_cast<const Slic3r::ExtrusionPath*>(entity)) {
        if (path->polyline.points.empty()) return;
        Marc::ScanSegmentPolyline seg;
        seg.polys = Slic3r::Polylines{ path->polyline };
        seg.type = override_type ? forced_type : role_to_segment(path->get_role());
        region->segment_polylines_.push_back(std::move(seg));
    } else if (const Slic3r::ExtrusionLoop* loop = dynamic_cast<const Slic3r::ExtrusionLoop*>(entity)) {
        for (const Slic3r::ExtrusionPath& p : loop->paths) {
            if (p.polyline.points.empty()) continue;
            Marc::ScanSegmentPolyline seg;
            seg.polys = Slic3r::Polylines{ p.polyline };
            seg.type = override_type ? forced_type : role_to_segment(p.get_role());
            region->segment_polylines_.push_back(std::move(seg));
        }
    } else if (const Slic3r::ExtrusionEntityCollection* coll =
               dynamic_cast<const Slic3r::ExtrusionEntityCollection*>(entity)) {
        for (const Slic3r::ExtrusionEntity* sub : coll->entities) {
            collect_extrusion_entity(sub, region, override_type, forced_type);
        }
    }
}

void scanSegments::segment_perimeters_region(Slic3r::LayerRegion* region)
{
    if (region->perimeters.entities.empty()) return;
    for (const Slic3r::ExtrusionEntity* e : region->perimeters.entities) {
        collect_extrusion_entity(e, region, false, Marc::CoreContour_Volume);
    }
}

void scanSegments::segment_fills_region(Slic3r::LayerRegion* region)
{
    if (!region->thin_fills.entities.empty()) {
        for (const Slic3r::ExtrusionEntity* e : region->thin_fills.entities) {
            collect_extrusion_entity(e, region, true, Marc::CoreContourHatch);
        }
    }

    // Closed concentric infill loops generated when scan_strategy == "concentric"
    if (!region->concentric_infill_polylines.empty()) {
        Marc::ScanSegmentPolyline seg;
        seg.polys = region->concentric_infill_polylines;
        seg.type = Marc::CoreContourHatch;
        region->segment_polylines_.push_back(std::move(seg));
    }
}

void scanSegments::segment_support_surfaces_region(Slic3r::LayerRegion* region)
{
    if (region->support_surfaces.surfaces.empty()) return;
    for (const Slic3r::Surface& s : region->support_surfaces.surfaces) {
        Marc::ScanSegmentPolyline seg;
        seg.polys = expolygon_to_polylines(s.expolygon);
        seg.type = Marc::ExternalSupports;
        region->segment_polylines_.push_back(std::move(seg));
    }
}

void scanSegments::segment_3d_support_polylines_region(Slic3r::LayerRegion* region)
{
    if (!region->support_contour_polylines.empty()) {
        Marc::ScanSegmentPolyline seg;
        seg.polys = region->support_contour_polylines;
        seg.type = Marc::SupportContourVolume;
        region->segment_polylines_.push_back(std::move(seg));
    }

    if (!region->support_point_exposures.empty()) {
        Marc::ScanSegmentPolyline seg;
        seg.type = Marc::PointSequence;
        seg.polys.reserve(region->support_point_exposures.size());
        for (const Slic3r::Line& ln : region->support_point_exposures) {
            Slic3r::Polyline pl;
            pl.points.reserve(2);
            pl.points.push_back(ln.a);
            pl.points.push_back(ln.b);
            seg.polys.push_back(std::move(pl));
        }
        region->segment_polylines_.push_back(std::move(seg));
    }
}

void scanSegments::segment_support_layer(const Slic3r::SupportLayer* layer)
{
    if (!layer) return;
    // Support islands as polygons ? ExternalSupports
    for (const Slic3r::ExPolygon& exp : layer->support_islands) {
        // For support layers, since they might not have regions, we need to handle differently.
        // Perhaps create a dummy region or find a way to store.
        // For now, since the user focused on LayerRegion, and support layers inherit from Layer,
        // if they have regions, populate them; otherwise, perhaps skip or handle separately.
        // But typically, support layers have their own structures.
        // To follow the instruction, if layer has regions, populate them.
        if (!layer->regions.empty()) {
            for (Slic3r::LayerRegion* region : layer->regions) {
                if (!region) continue;
                Marc::ScanSegmentPolyline seg;
                seg.polys = expolygon_to_polylines(exp);
                seg.type = Marc::ExternalSupports;
                region->segment_polylines_.push_back(std::move(seg));
            }
        }
        // If no regions, perhaps we need to create one or store elsewhere.
        // For simplicity, if no regions, skip for now.
    }
    for (const Slic3r::ExtrusionEntity* e : layer->support_fills.entities) {
        if (const Slic3r::ExtrusionPath* path = dynamic_cast<const Slic3r::ExtrusionPath*>(e)) {
            if (!layer->regions.empty()) {
                for (Slic3r::LayerRegion* region : layer->regions) {
                    if (!region) continue;
                    Marc::ScanSegmentPolyline seg;
                    seg.polys = Slic3r::Polylines{ path->polyline };
                    seg.type = Marc::ExternalSupports;
                    region->segment_polylines_.push_back(std::move(seg));
                }
            }
        }
    }
    for (const Slic3r::ExtrusionEntity* e : layer->support_interface_fills.entities) {
        if (const Slic3r::ExtrusionPath* path = dynamic_cast<const Slic3r::ExtrusionPath*>(e)) {
            if (!layer->regions.empty()) {
                for (Slic3r::LayerRegion* region : layer->regions) {
                    if (!region) continue;
                    Marc::ScanSegmentPolyline seg;
                    seg.polys = Slic3r::Polylines{ path->polyline };
                    seg.type = Marc::ExternalSupports;
                    region->segment_polylines_.push_back(std::move(seg));
                }
            }
        }
    }
}

Slic3r::Polylines scanSegments::polygon_to_polylines(const Slic3r::Polygon& poly)
{
    return Slic3r::Polylines{ poly.split_at_first_point() };
}

Slic3r::Polylines scanSegments::expolygon_to_polylines(const Slic3r::ExPolygon& exp)
{
    Slic3r::Polylines pls = polygon_to_polylines(exp.contour);
    for (const auto& hole : exp.holes) {
        Slic3r::Polylines hpl = polygon_to_polylines(hole);
        pls.insert(pls.end(), hpl.begin(), hpl.end());
    }
    return pls;
}

Marc::ThermalSegmentType scanSegments::role_to_segment(Slic3r::ExtrusionRole role)
{
    using namespace Slic3r;
    switch (role) {
        case erPerimeter:             return Marc::CoreContour_Volume;
        case erExternalPerimeter:     return Marc::CoreContour_Volume;
        case erOverhangPerimeter:     return Marc::CoreContour_Overhang;
        case erInternalInfill:        return Marc::CoreNormalHatch;
        case erSolidInfill:           return Marc::CoreContourHatch;
        case erTopSolidInfill:        return Marc::CoreContourHatch;
        case erBridgeInfill:          return Marc::CoreOverhangHatch;
        case erGapFill:               return Marc::CoreContourHatch;
        case erSkirt:                 return Marc::CoreContour_Volume;
        case erSupportMaterial:       return Marc::ExternalSupports;
        case erSupportMaterialInterface:return Marc::ExternalSupports;
        case erNone:                  return Marc::CoreContour_Volume;
        default:                      return Marc::CoreContour_Volume;
    }
}

} // namespace Marc
