package com.graphhopper.trailmap.analysis.gravel;

import com.graphhopper.routing.ev.BooleanEncodedValue;
import com.graphhopper.routing.ev.EnumEncodedValue;
import com.graphhopper.routing.ev.IntEncodedValue;
import com.graphhopper.routing.ev.RoadClass;
import com.graphhopper.routing.ev.UrbanDensity;
import com.graphhopper.routing.ev.VehicleAccess;
import com.graphhopper.routing.util.AllEdgesIterator;
import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.storage.NodeAccess;
import com.graphhopper.trailmap.TrailmapGraphHopper;
import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilter;
import com.graphhopper.trailmap.analysis.gravel.prune.NetworkFilters;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRole;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRoleClassifier;
import com.graphhopper.trailmap.shared.GravelScale;
import com.graphhopper.trailmap.shared.MtbScale;
import com.graphhopper.trailmap.shared.PredictedHighway;
import com.graphhopper.trailmap.shared.PredictedSurface;
import com.graphhopper.util.EdgeIteratorState;
import org.junit.jupiter.api.Test;

import java.io.File;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * PRODUCTISED DIAGNOSTIC — "why is OSM way X a near-miss gravel candidate, or not?"
 *
 * <p>Run it: {@code bash gravel-viz/why_near_miss.sh <wayId> [moreIds...]} (or directly with
 * {@code -Dgravel.diag.ways=113985655,113985635}). For each way it prints the encoded values the
 * candidate predicate reads ({@code road_class}, {@code gravel_scale}, {@code predicted_surface},
 * {@code mtb_scale}, <b>{@code urban_density}</b>, bike access), the baseline role, then each gate of
 * <b>both</b> candidate predicates — {@link EdgeRoleClassifier#isNearMissCandidate} (the {@code
 * road_surface} kind) and {@link EdgeRoleClassifier#isTrackCandidate} (the {@code track} kind) — with
 * a PASS/FAIL and the offending value, and — for a way that IS promoted — which kind it was promoted
 * as and whether it then survives the network filter ({@code keptA}/{@code keptB}).</p>
 *
 * <p>Both kinds are reported because the near-miss pass promotes both: judging a way by the
 * {@code road_surface} gates alone reports every track candidate as a failure on
 * {@code predicted_surface}, which is wrong.</p>
 *
 * <p>This is the near-miss analogue of {@code why_way.sh}. It runs against the urban-density-enabled
 * analysis graph ({@link #GRAPH}); the user's observation outranks this tool if they disagree — then
 * the tool/graph is the suspect, never the user.</p>
 */
class GravelWhyNearMissTest {

    private static final String DATA = "/Users/suomimar/Dropbox/dev/map-server/routing_v2/data";
    private static final String REGION = "finland_3";
    private static final String PBF = DATA + "/" + REGION + ".osm.pbf";
    /**
     * Graph cache, named after the PBF on purpose. GraphHopper loads an existing cache and ignores
     * {@code datareader.file}, so a cache built from another extract would be analysed silently —
     * deriving the directory from {@link #REGION} makes that impossible. It must also be a
     * near-miss cache (urban_density enabled at import), hence the {@code -nearmiss-} infix.
     */
    private static final String GRAPH = DATA + "/" + REGION + "-nearmiss-gh";
    private static final double THRESHOLD = 2000;

    @Test
    void explainNearMiss() {
        DiagConfig diag = DiagConfig.fromSystemProperties(PBF, GRAPH);
        System.out.println(diag.effectiveSettings());
        assumeTrue(diag.pbfExists(), "PBF " + diag.pbf + " not present — skipping");
        long[] ways = parseWays(System.getProperty("gravel.diag.ways", "113985655,113985635,113985621"));

        GravelAnalysisConfig cfg = diag.cfg;
        cfg.emitNearMiss = true;                    // this diagnostic IS the near-miss pass
        cfg.validate();

        TrailmapGraphHopper hopper = GravelSegmentTool.buildAndImport(diag.pbf, diag.graph,
                cfg.urbanDensityThreads, cfg.urbanDensityResidentialSensitivity, cfg.mtkFile);
        try {
            BaseGraph graph = hopper.getBaseGraph();
            EncodingManager em = hopper.getEncodingManager();
            // near-miss is OSM-only: on an MTK graph it reads the OSM copies, as the pass does
            GravelSegmentTool.ClassifierInputs in = GravelSegmentTool.nearMissInputs(em);
            System.out.println("[settings] graph carries MTK values: " + GravelSegmentTool.hasOsmCopies(em)
                    + " (near-miss gates read " + in.gravelScale + ", " + in.predictedSurface + ", " + in.mtbScale + ")");

            EnumEncodedValue<RoadClass> rcEnc = em.getEnumEncodedValue(RoadClass.KEY, RoadClass.class);
            EnumEncodedValue<GravelScale> gsEnc = em.getEnumEncodedValue(in.gravelScale, GravelScale.class);
            EnumEncodedValue<PredictedSurface> psEnc = em.getEnumEncodedValue(in.predictedSurface, PredictedSurface.class);
            EnumEncodedValue<MtbScale> mtbEnc = em.getEnumEncodedValue(in.mtbScale, MtbScale.class);
            EnumEncodedValue<PredictedHighway> phEnc = em.getEnumEncodedValue(PredictedHighway.KEY, PredictedHighway.class);
            EnumEncodedValue<UrbanDensity> udEnc = em.hasEncodedValue(UrbanDensity.KEY)
                    ? em.getEnumEncodedValue(UrbanDensity.KEY, UrbanDensity.class) : null;
            IntEncodedValue widEnc = em.getIntEncodedValue("osm_way_id");
            String bikeKey = VehicleAccess.key("bike");
            BooleanEncodedValue bikeEnc = em.hasEncodedValue(bikeKey) ? em.getBooleanEncodedValue(bikeKey) : null;

            EdgeRoleClassifier classifier =
                    EdgeRoleClassifier.create(cfg, em, in.gravelScale, in.mtbScale, in.predictedSurface);

            // The candidate projection + filter verdict, so we can also report filter survival for a
            // promoted way (the "well-connected" gate) — exactly what the near-miss pass computes.
            GravelSegmentTool.NearMissGraph nm =
                    GravelSegmentTool.buildCandidateAnalysisGraph(graph, em, cfg, new GravelSegmentTool.Stats());
            GravelSegmentTool.closePermit(graph, em, cfg, nm.ag);   // as the production near-miss pass (V2 only)
            double tau = diag.tau();
            GravelNetworkFilter.Verdict vd = NetworkFilters.create(cfg, nm.ag, tau).analyze();

            System.out.println("\n###############  WHY-NEAR-MISS DIAGNOSTIC (" + cfg.filterAlgorithm
                    + ", τ=" + (int) cfg.gravelSizeThresholdM + "m)  ###############");
            System.out.println("candidateMissingSurfaces=" + cfg.candidateMissingSurfaces
                    + "  candidateUrbanDensities=" + cfg.candidateUrbanDensities
                    + "  candidateTrackGravelScales=" + cfg.candidateTrackGravelScales
                    + (udEnc == null ? "  [WARNING: urban_density EV absent in this graph!]" : ""));
            for (long w : ways)
                explain(graph, em, nm, vd, classifier, rcEnc, gsEnc, psEnc, mtbEnc, phEnc, udEnc, widEnc,
                        bikeEnc, cfg, w);
            System.out.println("####################################################################\n");
        } finally {
            hopper.close();
        }
    }

    private void explain(BaseGraph graph, EncodingManager em, GravelSegmentTool.NearMissGraph nm,
                         GravelNetworkFilter.Verdict vd, EdgeRoleClassifier classifier,
                         EnumEncodedValue<RoadClass> rcEnc, EnumEncodedValue<GravelScale> gsEnc,
                         EnumEncodedValue<PredictedSurface> psEnc, EnumEncodedValue<MtbScale> mtbEnc,
                         EnumEncodedValue<PredictedHighway> phEnc, EnumEncodedValue<UrbanDensity> udEnc,
                         IntEncodedValue widEnc, BooleanEncodedValue bikeEnc, GravelAnalysisConfig cfg,
                         long wayId) {
        // Find a representative base-graph edge for this OSM way (a way's edges share its tags).
        EdgeIteratorState rep = null;
        AllEdgesIterator it = graph.getAllEdges();
        while (it.next()) {
            if ((it.get(widEnc) & 0xFFFFFFFFL) == wayId) {
                rep = graph.getEdgeIteratorState(it.getEdge(), it.getAdjNode());
                break;
            }
        }
        System.out.println("\n=== way " + wayId + " ===");
        if (rep == null) {
            System.out.println("  not present in this PBF/graph.");
            return;
        }

        RoadClass roadClass = rep.get(rcEnc);
        GravelScale gravel = rep.get(gsEnc);
        PredictedSurface surface = rep.get(psEnc);
        MtbScale mtb = rep.get(mtbEnc);
        PredictedHighway ph = rep.get(phEnc);
        UrbanDensity ud = udEnc == null ? null : rep.get(udEnc);
        boolean bikeFwd = bikeEnc == null || rep.get(bikeEnc);
        boolean bikeRev = bikeEnc == null || rep.getReverse(bikeEnc);
        EdgeRole baselineRole = classifier.classify(rep);
        String name = rep.getName() == null ? "" : rep.getName();

        System.out.printf("  '%s'  road_class=%s  predicted_highway=%s%n", name, roadClass, ph);
        System.out.printf("  gravel_scale=%s  predicted_surface=%s  mtb_scale=%s  urban_density=%s  bike(fwd/rev)=%s/%s%n",
                gravel, surface, mtb, ud == null ? "<absent>" : ud, bikeFwd, bikeRev);
        System.out.println("  baseline role = " + baselineRole);

        // Gate-by-gate evaluation of BOTH candidate predicates (caller promotes only baseline-ANCHOR,
        // testing road_surface first and falling back to track — the order used by
        // GravelSegmentTool.buildCandidateAnalysisGraph).
        boolean gRole = baselineRole == EdgeRole.ANCHOR;
        boolean gBike = bikeFwd || bikeRev;

        // --- kind "road_surface": would be TARGET but the surface tag is missing ---
        boolean gGravel = cfg.targetGravelScales.contains(gravel);
        boolean gMtb = !cfg.mtbTrailScales.contains(mtb);
        boolean gSurface = cfg.candidateMissingSurfaces.contains(surface);
        boolean gUrban = ud != null && cfg.candidateUrbanDensities.contains(ud);
        System.out.println("  road_surface-candidate gates:");
        System.out.printf("    %s baseline role is ANCHOR%n", mark(gRole));
        System.out.printf("    %s gravel_scale %s ∈ %s%n", mark(gGravel), gravel, cfg.targetGravelScales);
        System.out.printf("    %s mtb_scale %s not a trail scale%n", mark(gMtb), mtb);
        System.out.printf("    %s predicted_surface %s ∈ %s%n", mark(gSurface), surface, cfg.candidateMissingSurfaces);
        System.out.printf("    %s bike-traversable%n", mark(gBike));
        System.out.printf("    %s urban_density %s ∈ %s%n", mark(gUrban),
                ud == null ? "<absent>" : ud, cfg.candidateUrbanDensities);

        // --- kind "track": an untagged/rough highway=track; deliberately NOT urban-gated ---
        boolean tTrack = roadClass == RoadClass.TRACK;
        boolean tBand = cfg.candidateTrackGravelScales.contains(gravel);
        System.out.println("  track-candidate gates:");
        System.out.printf("    %s baseline role is ANCHOR%n", mark(gRole));
        System.out.printf("    %s road_class %s is TRACK%n", mark(tTrack), roadClass);
        System.out.printf("    %s gravel_scale %s ∈ %s%n", mark(tBand), gravel, cfg.candidateTrackGravelScales);
        System.out.printf("    %s bike-traversable%n", mark(gBike));
        System.out.println("    (no urban_density gate for this kind)");

        boolean roadKind = gRole && classifier.isNearMissCandidate(rep);
        boolean trackKind = gRole && !roadKind && classifier.isTrackCandidate(rep);
        String kind = roadKind ? "road_surface" : trackKind ? "track" : null;
        if (kind == null) {
            StringBuilder roadFail = new StringBuilder();
            if (!gRole) roadFail.append("role≠ANCHOR ");
            if (!gGravel) roadFail.append("gravel_scale ");
            if (!gMtb) roadFail.append("mtb ");
            if (!gSurface) roadFail.append("predicted_surface ");
            if (!gBike) roadFail.append("bike-access ");
            if (!gUrban) roadFail.append("urban_density ");
            StringBuilder trackFail = new StringBuilder();
            if (!gRole) trackFail.append("role≠ANCHOR ");
            if (!tTrack) trackFail.append("road_class≠TRACK ");
            if (!tBand) trackFail.append("gravel_scale ");
            if (!gBike) trackFail.append("bike-access ");
            System.out.println("  >>> NOT a candidate of either kind.");
            System.out.println("      road_surface failing gate(s): " + roadFail.toString().trim());
            System.out.println("      track        failing gate(s): " + trackFail.toString().trim());
            return;
        }

        // Promoted: report whether it then survives the network filter (the "well-connected" gate).
        int promoted = 0, kA = 0, kB = 0;
        for (int e = 0; e < nm.ag.edgeCount(); e++) {
            if ((nm.ag.osmWayId(e) & 0xFFFFFFFFL) != wayId || !nm.isCandidate[e]) continue;
            promoted++;
            if (vd.keptA[e]) kA++;
            if (vd.keptB[e]) kB++;
        }
        boolean survives = kA > 0 || kB > 0;
        System.out.printf("  >>> CANDIDATE (%s) — promoted %d edge(s); filter %s (keptA=%d, keptB=%d)%n",
                kind, promoted, survives ? "KEEPS (in near-miss output)" : "DROPS as not-well-connected",
                kA, kB);
        if (!survives && promoted > 0)
            System.out.println("      (passes the tag/urban predicate but is a dead-end/stub when promoted to gravel)");
        printFirstCoord(graph, wayId, widEnc);
    }

    private void printFirstCoord(BaseGraph graph, long wayId, IntEncodedValue widEnc) {
        AllEdgesIterator it = graph.getAllEdges();
        while (it.next()) {
            if ((it.get(widEnc) & 0xFFFFFFFFL) == wayId) {
                NodeAccess na = graph.getNodeAccess();
                System.out.printf("      at ~(%.5f,%.5f)%n", na.getLat(it.getBaseNode()), na.getLon(it.getBaseNode()));
                return;
            }
        }
    }

    private static String mark(boolean ok) {
        return ok ? "[PASS]" : "[FAIL]";
    }

    private static long[] parseWays(String s) {
        String[] p = s.split(",");
        long[] out = new long[p.length];
        for (int i = 0; i < p.length; i++) out[i] = Long.parseLong(p[i].trim());
        return out;
    }
}
