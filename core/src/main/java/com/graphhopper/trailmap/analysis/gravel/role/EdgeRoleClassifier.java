/*
 * Trailmap - Gravel Segment Analysis
 *
 * Phase B role classifier: the ordered cascade from docs/gravel_segments_design.md §3.3.
 * Pure function of encoded values read from an edge; first match wins.
 */
package com.graphhopper.trailmap.analysis.gravel.role;

import com.graphhopper.routing.ev.BooleanEncodedValue;
import com.graphhopper.routing.ev.EnumEncodedValue;
import com.graphhopper.routing.ev.RoadClass;
import com.graphhopper.routing.ev.UrbanDensity;
import com.graphhopper.routing.ev.VehicleAccess;
import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.trailmap.analysis.gravel.GravelAnalysisConfig;
import com.graphhopper.trailmap.shared.GravelScale;
import com.graphhopper.trailmap.shared.MtbScale;
import com.graphhopper.trailmap.shared.PredictedSurface;
import com.graphhopper.util.EdgeIteratorState;

/**
 * Classifies an edge into a {@link EdgeRole} by evaluating an ordered cascade:
 *
 * <pre>
 * TARGET  if gravel_scale ∈ TARGET_GRAVEL_SCALES AND predicted_surface ∈ TARGET_SURFACES
 *            AND mtb_scale ∉ MTB_TRAIL_SCALES              (qualifying gravel — the only output)
 * IGNORED else if road_class ∈ IGNORED_ROAD_CLASSES        (non-rideable pedestrian: path/footway/…)
 * IGNORED else if road_class == TRACK
 *            AND gravel_scale ∈ IGNORED_TRACK_GRAVEL_SCALES (track too rough to ride: hike-a-bike)
 * ANCHOR  otherwise                                        (rideable non-gravel: roads/tracks/cycleways)
 * </pre>
 *
 * The three roles are the load-bearing model. ANCHOR is never output but counts for
 * <i>connectivity</i> — a gravel road woven into the network by a service road, drivable track,
 * cycleway, etc. must not look like a dead-end. IGNORED is excluded entirely: a {@code highway=path}
 * (or footway/steps/…) is not a rideable connector, so a gravel "loop" closing only through one is
 * still a dead-end. The downstream {@code GravelNetworkFilter} decides dead-ends from cycles in the
 * TARGET ∪ ANCHOR graph.
 */
public class EdgeRoleClassifier {

    private final GravelAnalysisConfig config;
    private final EnumEncodedValue<GravelScale> gravelScaleEnc;
    private final EnumEncodedValue<RoadClass> roadClassEnc;
    private final EnumEncodedValue<MtbScale> mtbScaleEnc;
    private final EnumEncodedValue<PredictedSurface> predictedSurfaceEnc;
    /** Trailmap bike access (BikeAccessParser). Null if the build does not carry it — gate disabled. */
    private final BooleanEncodedValue bikeAccessEnc;
    /** GraphHopper urban density (rural/residential/city). Null unless the near-miss pass enabled it —
     *  {@link #isNearMissCandidate} returns false when absent (the urban filter cannot be applied). */
    private final EnumEncodedValue<UrbanDensity> urbanDensityEnc;

    public EdgeRoleClassifier(GravelAnalysisConfig config,
                              EnumEncodedValue<GravelScale> gravelScaleEnc,
                              EnumEncodedValue<RoadClass> roadClassEnc,
                              EnumEncodedValue<MtbScale> mtbScaleEnc,
                              EnumEncodedValue<PredictedSurface> predictedSurfaceEnc,
                              BooleanEncodedValue bikeAccessEnc,
                              EnumEncodedValue<UrbanDensity> urbanDensityEnc) {
        this.config = config;
        this.gravelScaleEnc = gravelScaleEnc;
        this.roadClassEnc = roadClassEnc;
        this.mtbScaleEnc = mtbScaleEnc;
        this.predictedSurfaceEnc = predictedSurfaceEnc;
        this.bikeAccessEnc = bikeAccessEnc;
        this.urbanDensityEnc = urbanDensityEnc;
    }

    /** Resolve EV handles from the encoding manager and build a classifier. */
    public static EdgeRoleClassifier create(GravelAnalysisConfig config, EncodingManager em) {
        return create(config, em, GravelScale.KEY, MtbScale.KEY, PredictedSurface.KEY);
    }

    /**
     * Same as {@link #create(GravelAnalysisConfig, EncodingManager)}, but reads gravel_scale, mtb_scale and
     * predicted_surface from the named encoded values: the near-miss passes pass the OSM-only copies of an
     * MTK graph ({@code GravelImportRegistry}). The cascade itself is unchanged.
     */
    public static EdgeRoleClassifier create(GravelAnalysisConfig config, EncodingManager em,
                                            String gravelScaleKey, String mtbScaleKey,
                                            String predictedSurfaceKey) {
        String bikeAccessKey = VehicleAccess.key("bike");
        return new EdgeRoleClassifier(config,
                em.getEnumEncodedValue(gravelScaleKey, GravelScale.class),
                em.getEnumEncodedValue(RoadClass.KEY, RoadClass.class),
                em.getEnumEncodedValue(mtbScaleKey, MtbScale.class),
                em.getEnumEncodedValue(predictedSurfaceKey, PredictedSurface.class),
                em.hasEncodedValue(bikeAccessKey) ? em.getBooleanEncodedValue(bikeAccessKey) : null,
                em.hasEncodedValue(UrbanDensity.KEY)
                        ? em.getEnumEncodedValue(UrbanDensity.KEY, UrbanDensity.class) : null);
    }

    public EdgeRole classify(EdgeIteratorState edge) {
        // Access pre-gate: a way a bicycle cannot legally traverse in EITHER direction is excluded
        // entirely (IGNORED) — it is neither gravel output nor a usable connector, exactly like a
        // non-rideable pedestrian way (a gravel "loop" closing only through it is still a dead-end).
        // bike_access is produced by BikeAccessParser, the authoritative Trailmap bike-access policy
        // (blocks no/restricted/military/emergency/private), so the qualifying access values are
        // decided there, never re-decided here.
        if (!isBikeTraversable(edge))
            return EdgeRole.IGNORED;
        GravelScale gravel = edge.get(gravelScaleEnc);
        RoadClass roadClass = edge.get(roadClassEnc);
        MtbScale mtb = edge.get(mtbScaleEnc);
        PredictedSurface surface = edge.get(predictedSurfaceEnc);
        return classify(gravel, roadClass, mtb, surface);
    }

    /** True iff a bicycle may traverse the edge in at least one direction (or access is unavailable). */
    private boolean isBikeTraversable(EdgeIteratorState edge) {
        return bikeAccessEnc == null || edge.get(bikeAccessEnc) || edge.getReverse(bikeAccessEnc);
    }

    /**
     * Whether an edge is eligible to act as a <b>Phase 2 connector</b>: a near-Target gravel way that
     * just misses the Target bands. Candidacy is by {@code gravel_scale} band (a key of {@code
     * connectorWeights}), gated by the same surface + bike-access rules as Target. Quality (the
     * cost-per-metre weight) is read from {@code connectorWeights} by the caller. Pure-quality test —
     * road class does not gate it (a near-Target track and a near-Target path are both candidates,
     * differing only by their weight).
     */
    public boolean isConnectorCandidate(EdgeIteratorState edge) {
        if (!isBikeTraversable(edge))
            return false;
        if (config.excludedSurfaces.contains(edge.get(predictedSurfaceEnc)))
            return false;
        return config.connectorWeights.containsKey(edge.get(gravelScaleEnc));
    }

    /**
     * Whether an edge is a <b>near-miss candidate</b> (BikeComplete): a way that would qualify as
     * TARGET <i>except</i> its surface tag is missing. It passes the same quality clauses as TARGET
     * ({@code gravel_scale ∈ targetGravelScales}, {@code mtb_scale ∉ mtbTrailScales}) but its {@code
     * predicted_surface} is an ambiguous "surface missing" value ({@link
     * GravelAnalysisConfig#candidateMissingSurfaces}, default {@code ASPHALT_OR_UNPAVED}) instead of a
     * committed non-asphalt surface — so the baseline classifier puts it in ANCHOR, not TARGET. The
     * {@code urban_density} gate ({@link GravelAnalysisConfig#candidateUrbanDensities}, default {@code
     * RURAL}) drops urban asphalt streets that merely lack the tag.
     *
     * <p>Returns false when the {@code urban_density} encoded value is unavailable (the near-miss pass
     * always enables it; without it the urban filter cannot be applied, so we flag nothing). The caller
     * is expected to promote only edges the baseline classifier put in ANCHOR (excludes already-TARGET
     * gravel and IGNORED pedestrian ways such as footways).</p>
     */
    public boolean isNearMissCandidate(EdgeIteratorState edge) {
        if (urbanDensityEnc == null)
            return false;
        if (!isBikeTraversable(edge))
            return false;
        return config.targetGravelScales.contains(edge.get(gravelScaleEnc))
                && !config.mtbTrailScales.contains(edge.get(mtbScaleEnc))
                && config.candidateMissingSurfaces.contains(edge.get(predictedSurfaceEnc))
                && config.candidateUrbanDensities.contains(edge.get(urbanDensityEnc));
    }

    /**
     * Whether an edge is a near-miss <b>track candidate</b>: a {@code highway=track} whose {@code
     * gravel_scale} is one of {@link GravelAnalysisConfig#candidateTrackGravelScales} (default {@code
     * THREE} — an untagged track). Like {@link #isNearMissCandidate} this would-be gravel just misses
     * TARGET for lack of surface info, but a track lands in a different band (ROUGH_GRAVEL / scale-THREE)
     * than an ambiguous road, so it has its own predicate. Bike-traversable; <b>not</b> urban-gated (a
     * track is rarely urban asphalt). The caller promotes only edges the baseline classifier put in
     * ANCHOR (a {@code gravel_scale=FOUR} track is already IGNORED, so excluded).
     */
    public boolean isTrackCandidate(EdgeIteratorState edge) {
        if (!isBikeTraversable(edge))
            return false;
        return edge.get(roadClassEnc) == RoadClass.TRACK
                && config.candidateTrackGravelScales.contains(edge.get(gravelScaleEnc));
    }

    /** Classify from decoded values; testable without an edge. {@code roadClass} is unused
     *  (kept for signature stability) — connectivity now comes from ALL edges being ANCHOR. */
    public EdgeRole classify(GravelScale gravel, RoadClass roadClass, MtbScale mtb,
                             PredictedSurface surface) {
        // TARGET — qualifying gravel: a rideable gravel_scale, a non-asphalt surface, and not a
        // genuine MTB trail. gravel_scale carries the quality judgement; the surface gate only
        // rejects paved / asphalt-ambiguous surfaces. Road type does not gate it.
        if (config.targetGravelScales.contains(gravel)
                && !config.excludedSurfaces.contains(surface)
                && !config.mtbTrailScales.contains(mtb))
            return EdgeRole.TARGET;
        // IGNORED — a non-rideable pedestrian way: excluded entirely, does NOT connect.
        if (config.ignoredRoadClasses.contains(roadClass))
            return EdgeRole.IGNORED;
        // IGNORED — a track too rough to be a real connector (hike-a-bike, gravel_scale FOUR by
        // default). Selective expansion of the ignored class: applies only to road_class==TRACK.
        if (roadClass == RoadClass.TRACK && config.ignoredTrackGravelScales.contains(gravel))
            return EdgeRole.IGNORED;
        // ANCHOR — a rideable non-gravel way (road / drivable track / cycleway): connects, not output.
        return EdgeRole.ANCHOR;
    }
}
