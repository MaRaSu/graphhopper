/*
 * Trailmap - Gravel Segment Analysis
 *
 * Import registry of the gravel analysis graph: the Trailmap registry plus OSM-only copies of the three
 * classifier inputs the MTK unit overwrites (gravel_scale, mtb_scale, predicted_surface).
 */
package com.graphhopper.trailmap.analysis.gravel;

import com.graphhopper.routing.ev.EnumEncodedValue;
import com.graphhopper.routing.ev.ImportUnit;
import com.graphhopper.trailmap.shared.GravelScale;
import com.graphhopper.trailmap.shared.GravelScaleParser;
import com.graphhopper.trailmap.shared.MtbScale;
import com.graphhopper.trailmap.shared.MtbScaleParser;
import com.graphhopper.trailmap.shared.PredictedSurface;
import com.graphhopper.trailmap.shared.PredictedSurfaceParser;
import com.graphhopper.trailmap.shared.TrailmapImportRegistry;

/**
 * The analysis graph runs the production MTK unit when {@code gravel.mtk_file} is set, so the stored
 * {@code gravel_scale}, {@code mtb_scale} and {@code predicted_surface} are routing's MTK-applied values.
 * The near-miss passes must stay OSM-only (owner, 2026-11-20, A64), so this registry adds
 * {@code osm_gravel_scale}, {@code osm_mtb_scale} and {@code osm_predicted_surface}: the same enums,
 * filled by the same parser classes from the way's own tags. The MTK unit never writes them, so they
 * hold exactly the values the graph had before MTK. Requested only when an MTK file is configured.
 *
 * <p>It also adds {@link GravelPermitParser#KEY} (edges with effective bicycle access {@code permit}), which the V2
 * filter's input closes (owner 2026-11-26). Requested by every gravel analysis import.</p>
 */
public class GravelImportRegistry extends TrailmapImportRegistry {

    public static final String OSM_GRAVEL_SCALE = "osm_gravel_scale";
    public static final String OSM_MTB_SCALE = "osm_mtb_scale";
    public static final String OSM_PREDICTED_SURFACE = "osm_predicted_surface";

    @Override
    public ImportUnit createImportUnit(String name) {
        // gravel-only (owner 2026-11-30): the routing registry never offers it, so the routing graph is unchanged
        if (GravelPermitParser.KEY.equals(name))
            return ImportUnit.create(name, props -> GravelPermitParser.create(),
                    (lookup, props) -> new GravelPermitParser(lookup.getBooleanEncodedValue(GravelPermitParser.KEY)));
        if (OSM_GRAVEL_SCALE.equals(name))
            return ImportUnit.create(name,
                    props -> new EnumEncodedValue<>(OSM_GRAVEL_SCALE, GravelScale.class),
                    (lookup, props) -> new GravelScaleParser(
                            lookup.getEnumEncodedValue(OSM_GRAVEL_SCALE, GravelScale.class)));
        if (OSM_MTB_SCALE.equals(name))
            return ImportUnit.create(name,
                    props -> new EnumEncodedValue<>(OSM_MTB_SCALE, MtbScale.class),
                    (lookup, props) -> new MtbScaleParser(
                            lookup.getEnumEncodedValue(OSM_MTB_SCALE, MtbScale.class)));
        if (OSM_PREDICTED_SURFACE.equals(name))
            return ImportUnit.create(name,
                    props -> new EnumEncodedValue<>(OSM_PREDICTED_SURFACE, PredictedSurface.class),
                    (lookup, props) -> new PredictedSurfaceParser(
                            lookup.getEnumEncodedValue(OSM_PREDICTED_SURFACE, PredictedSurface.class)));
        return super.createImportUnit(name);
    }
}
