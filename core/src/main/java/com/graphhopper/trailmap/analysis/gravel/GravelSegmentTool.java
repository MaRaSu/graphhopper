/*
 * Trailmap - Gravel Segment Analysis
 *
 * CLI entry point and orchestration for the well-connected gravel-network extractor.
 * Offline batch job: build a dedicated analysis graph from a PBF, run Phases B–F in
 * process, write two JSON artifacts, exit. See docs/gravel_segments_design.md §2, §16.
 *
 * Run (no shell pipes/redirects needed; the tool writes files directly):
 *   java -cp <classpath> com.graphhopper.trailmap.analysis.gravel.GravelSegmentTool \
 *        datareader.file=finland.osm.pbf graph.location=gravel-analysis-gh \
 *        gravel.size_threshold_m=300 out.dir=gravel-out
 */
package com.graphhopper.trailmap.analysis.gravel;

import com.graphhopper.GraphHopperConfig;
import com.graphhopper.config.Profile;
import com.graphhopper.json.Statement;
import com.graphhopper.routing.ev.BooleanEncodedValue;
import com.graphhopper.routing.ev.EnumEncodedValue;
import com.graphhopper.routing.ev.IntEncodedValue;
import com.graphhopper.routing.ev.RoadClass;
import com.graphhopper.routing.ev.UrbanDensity;
import com.graphhopper.trailmap.mtk.MtkWayAttrsParser;
import com.graphhopper.trailmap.shared.GravelScale;
import com.graphhopper.trailmap.shared.MtbScale;
import com.graphhopper.trailmap.shared.PredictedHighway;
import com.graphhopper.trailmap.shared.PredictedSurface;
import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.trailmap.TrailmapGraphHopper;
import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.group.LogicalRoadGrouper;
import com.graphhopper.trailmap.analysis.gravel.output.GravelOutputWriter;
import com.graphhopper.trailmap.analysis.gravel.prune.ConnectorOutputClassifier;
import com.graphhopper.trailmap.analysis.gravel.prune.ConnectorResolver;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilter;
import com.graphhopper.trailmap.analysis.gravel.prune.NetworkFilter;
import com.graphhopper.trailmap.analysis.gravel.prune.NetworkFilters;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRole;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRoleClassifier;
import com.graphhopper.routing.util.AllEdgesIterator;
import com.graphhopper.util.CustomModel;
import com.graphhopper.util.PMap;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import java.io.File;
import java.util.Arrays;
import java.util.Collections;

/**
 * Orchestrates the gravel-network extraction. All tuning lives in {@link GravelAnalysisConfig};
 * scalar/boolean levers can be overridden on the command line, the enum-set levers are edited
 * on the config object.
 */
public class GravelSegmentTool {

    private static final Logger LOGGER = LoggerFactory.getLogger(GravelSegmentTool.class);

    /**
     * Encoded values the analysis reads (§3.2 / §4.2). {@code osm_way_id} is added here only;
     * {@code predicted_highway} is read only to emit per-way styling attributes (Phase F sugar).
     */
    private static final String ENCODED_VALUES =
            "road_class, surface, track_type, gravel_scale, mtb_scale, predicted_highway, "
            + "predicted_surface, osm_way_id, road_name_hash, bike_access, " + GravelPermitParser.KEY;

    /**
     * Added to {@link #ENCODED_VALUES} only when an MTK file is configured: the OSM-only copies the
     * near-miss passes classify from, then the production MTK unit (its line in gh-src's prod config is
     * {@code mtk_way_attrs|file=…}; the unit's defaults are the ones production runs with).
     */
    private static final String MTK_ENCODED_VALUES = GravelImportRegistry.OSM_GRAVEL_SCALE + ", "
            + GravelImportRegistry.OSM_MTB_SCALE + ", " + GravelImportRegistry.OSM_PREDICTED_SURFACE + ", "
            + MtkWayAttrsParser.KEY + "|file=";

    /** The encoded values one classification reads for gravel_scale, mtb_scale and predicted_surface. */
    static final class ClassifierInputs {
        final String gravelScale, mtbScale, predictedSurface;
        ClassifierInputs(String gravelScale, String mtbScale, String predictedSurface) {
            this.gravelScale = gravelScale;
            this.mtbScale = mtbScale;
            this.predictedSurface = predictedSurface;
        }
    }

    /** The graph's stored values: MTK-applied when the import ran the MTK unit, as routing uses them. */
    static final ClassifierInputs ROUTING_INPUTS =
            new ClassifierInputs(GravelScale.KEY, MtbScale.KEY, PredictedSurface.KEY);
    /** The OSM-only copies ({@link GravelImportRegistry}). */
    static final ClassifierInputs OSM_INPUTS = new ClassifierInputs(GravelImportRegistry.OSM_GRAVEL_SCALE,
            GravelImportRegistry.OSM_MTB_SCALE, GravelImportRegistry.OSM_PREDICTED_SURFACE);

    /** True when the graph carries the OSM-only copies, i.e. it was imported with an MTK file. */
    static boolean hasOsmCopies(EncodingManager em) {
        return em.hasEncodedValue(GravelImportRegistry.OSM_GRAVEL_SCALE);
    }

    /** The near-miss passes stay OSM-only (owner, 2026-11-20, A64): the OSM copies when the graph has
     *  them, else the stored values (no MTK import: those are OSM-only already). */
    static ClassifierInputs nearMissInputs(EncodingManager em) {
        return hasOsmCopies(em) ? OSM_INPUTS : ROUTING_INPUTS;
    }

    /** KVStorage key under which OSMReader stores the street ref (Parameters.Details.STREET_REF). */
    private static final String STREET_REF = "street_ref";

    /** Run statistics, surfaced for logging and tests. */
    public static class Stats {
        public int nodes, workingEdges;
        public long targetEdges, anchorEdges, ignoredEdges, connectorEdges;
        public int connectorChainsAdmitted, connectorEdgesAdmitted, connectorEdgesRemoved;
        public int prunedNotNetwork, logicalRoads, qualifyingWays;
        public File waysFile, roadsFile, attrsFile, segmentsFile;
        /** way id → {gravel_scale, predicted_highway, predicted_surface} for TARGET edges (styling sugar). */
        public final java.util.Map<Long, String[]> wayAttrs = new java.util.HashMap<>();
        /** way id → "through" (case A: 2-vertex-connected to the road grid) or "island" (case B:
         *  standalone cluster rescued by τ). A way with both is labelled "through". */
        public final java.util.Map<Long, String> wayConnectivity = new java.util.HashMap<>();
        /** Ways carrying both a through-route edge and an island edge (labelled "through"). */
        public int mixedConnectivityWays;

        // --- Near-miss ("gravel segment candidate") pass (only when cfg.emitNearMiss) ---
        /** Analysis edges promoted from ANCHOR to TARGET as near-miss candidates (road_surface + track). */
        public long nearMissCandidateEdges;
        /** Distinct candidate way IDs that survived the network filter (the near-miss output). */
        public int nearMissWays;
        public File nearMissWaysFile, nearMissRoadsFile, nearMissAttrsFile, nearMissSegmentsFile;
        /** Candidate way id → {gravel_scale, predicted_highway, predicted_surface, urban_density,
         *  candidate_kind} (styling sugar). candidate_kind ∈ {road_surface, track}. */
        public final java.util.Map<Long, String[]> nearMissWayAttrs = new java.util.HashMap<>();
        /** Candidate way id → "through" (case A) or "island" (case B). */
        public final java.util.Map<Long, String> nearMissWayConnectivity = new java.util.HashMap<>();

        /** Baseline kept-gravel way IDs, and baseline-admitted connector BASE-graph edge ids (ghEdgeId,
         *  stable across graph builds), captured for the connector-relaxation diff. */
        public final java.util.Set<Long> baselineKeptTargetWays = new java.util.HashSet<>();
        public final java.util.Set<Integer> baselineKeptConnectorGhEdges = new java.util.HashSet<>();

        // --- Connector-relaxation near-miss pass (only when emitNearMiss && enableConnectors) ---
        public int strandedGravelWays, connectorCandidateWays;
        public File nmConnWaysFile, nmConnRoadsFile, nmConnAttrsFile, nmConnSegmentsFile;
        /** Way id → {gravel_scale, predicted_highway, predicted_surface, null, candidate_kind} where
         *  candidate_kind ∈ {connector_gravel (stranded real gravel), connector_way (the over-budget
         *  connector to improve)}. */
        public final java.util.Map<Long, String[]> nmConnWayAttrs = new java.util.HashMap<>();
        public final java.util.Map<Long, String> nmConnWayConnectivity = new java.util.HashMap<>();
    }

    public static void main(String[] args) throws Exception {
        PMap pm = PMap.read(args);

        String pbf = pm.getString("datareader.file", "");
        String graphLocation = pm.getString("graph.location", "gravel-analysis-gh");
        String outDir = pm.getString("out.dir", "gravel-out");
        if (pbf.isEmpty())
            throw new IllegalArgumentException("datareader.file=<path to OSM PBF> is required");

        GravelAnalysisConfig cfg = new GravelAnalysisConfig();
        cfg.gravelSizeThresholdM = pm.getDouble("gravel.size_threshold_m", Double.NaN);
        cfg.islandSizeThresholdM = pm.getDouble("gravel.island_threshold_m", Double.NaN);
        cfg.requireSameRef = pm.getBool("gravel.require_same_ref", cfg.requireSameRef);
        cfg.emitUnnamed = pm.getBool("gravel.emit_unnamed", cfg.emitUnnamed);
        cfg.enableConnectors = pm.getBool("gravel.enable_connectors", cfg.enableConnectors);
        cfg.connectorCostBudget = pm.getDouble("gravel.connector_cost_budget", cfg.connectorCostBudget);
        cfg.emitNearMiss = pm.getBool("gravel.emit_near_miss", cfg.emitNearMiss);
        cfg.urbanDensityThreads = pm.getInt("gravel.urban_density_threads", cfg.urbanDensityThreads);
        cfg.urbanDensityResidentialSensitivity = pm.getDouble(
                "gravel.urban_density_residential_sensitivity", cfg.urbanDensityResidentialSensitivity);
        cfg.connectorNearMissBudgetMultiplier = pm.getDouble(
                "gravel.connector_near_miss_budget_multiplier", cfg.connectorNearMissBudgetMultiplier);
        cfg.filterAlgorithm = parseFilterAlgorithm(
                pm.getString("gravel.filter_algorithm", cfg.filterAlgorithm.name()));
        cfg.gridMinBlockLenM = pm.getDouble("gravel.grid_min_block_len_m", cfg.gridMinBlockLenM);
        cfg.accessMinComponentCyclicRoadM = pm.getDouble(
                "gravel.access_min_component_cyclic_road_m", cfg.accessMinComponentCyclicRoadM);
        cfg.v2TrunkM = pm.getDouble("gravel.v2_trunk_m", cfg.v2TrunkM);
        cfg.v2OutAndBackRatio = pm.getDouble("gravel.v2_out_and_back_ratio", cfg.v2OutAndBackRatio);
        cfg.mtkFile = pm.getString("gravel.mtk_file", cfg.mtkFile);
        cfg.validate();
        LOGGER.info("Network filter: {} (V2 levers: grid_min_block_len_m={} "
                        + "access_min_component_cyclic_road_m={} trunk_m={} out_and_back_ratio={}; "
                        + "legacy lever: grid_min_component_core_len_m={})",
                cfg.filterAlgorithm, cfg.gridMinBlockLenM, cfg.accessMinComponentCyclicRoadM,
                cfg.v2TrunkM, cfg.v2OutAndBackRatio, cfg.gridMinComponentCoreLenM);

        run(cfg, pbf, graphLocation, new File(outDir));
    }

    /**
     * Parse {@code gravel.filter_algorithm} case-insensitively, failing fast with the accepted values
     * rather than silently falling back to the default.
     */
    public static GravelAnalysisConfig.FilterAlgorithm parseFilterAlgorithm(String raw) {
        String s = raw == null ? "" : raw.trim();
        for (GravelAnalysisConfig.FilterAlgorithm a : GravelAnalysisConfig.FilterAlgorithm.values())
            if (a.name().equalsIgnoreCase(s)) return a;
        throw new IllegalArgumentException("gravel.filter_algorithm=" + raw + " is not valid; accepted: "
                + Arrays.toString(GravelAnalysisConfig.FilterAlgorithm.values()) + " (case-insensitive)");
    }

    /**
     * Run the full extraction (Phases A–F) and write the two JSON artifacts. Returns
     * statistics. The config's {@link GravelAnalysisConfig#validate()} should be called first.
     */
    public static Stats run(GravelAnalysisConfig cfg, String pbf, String graphLocation, File outDir)
            throws java.io.IOException {
        Stats st = new Stats();
        // The near-miss pass needs urban_density; enabling it adds one encoded value to the import but
        // never affects the baseline classification, so baseline output stays byte-identical.
        int urbanDensityThreads = cfg.emitNearMiss ? cfg.urbanDensityThreads : 0;
        TrailmapGraphHopper hopper = buildAndImport(pbf, graphLocation, urbanDensityThreads,
                cfg.urbanDensityResidentialSensitivity, cfg.mtkFile);
        try {
            BaseGraph graph = hopper.getBaseGraph();
            EncodingManager em = hopper.getEncodingManager();
            runBaseline(graph, em, cfg, outDir, st);
            if (cfg.emitNearMiss) {
                // The connector near-miss pass diffs against the baseline's kept sets. With MTK the real
                // baseline classified from MTK values, so the OSM-only kept sets come from a replay of the
                // same baseline steps on the OSM copies (no output written).
                if (cfg.enableConnectors && hasOsmCopies(em))
                    captureBaselineKeptSets(filteredBaselineGraph(graph, em, cfg, new Stats(), OSM_INPUTS).ag, st);
                runNearMissPass(graph, em, cfg, outDir, st);
                if (cfg.enableConnectors)
                    runConnectorNearMiss(graph, em, cfg, outDir, st);
            }
            return st;
        } finally {
            hopper.close();
        }
    }

    /**
     * Baseline extraction (Phases A–H): the original, unchanged pipeline that writes
     * {@code qualifying_ways.json} and the three companion artifacts. Identical behaviour to before the
     * near-miss feature was added.
     */
    static void runBaseline(BaseGraph graph, EncodingManager em, GravelAnalysisConfig cfg, File outDir,
                            Stats st) throws java.io.IOException {
            FilteredGraph fg = filteredBaselineGraph(graph, em, cfg, st, ROUTING_INPUTS);
            AnalysisGraph ag = fg.ag;
            GravelNetworkFilter.Verdict verdict = fg.verdict;
            // Output-only: split admitted connectors into needed (bridge) vs redundant. Never mutates
            // connectivity — it runs on the already-filtered graph.
            boolean[] neededConnector = cfg.enableConnectors && cfg.connectorMarkRedundant
                    ? ConnectorOutputClassifier.classify(ag) : null;
            collectConnectivity(ag, verdict, neededConnector, st);
            LOGGER.info("Network filter (Step 2 {}): dropped {} TARGET edges; connectivity tagged "
                    + "({} ways carry both through & island)",
                    cfg.enableStandaloneRescue ? "on, τ=" + cfg.effectiveIslandThresholdM() + "m" : "off",
                    st.prunedNotNetwork, st.mixedConnectivityWays);

            // Capture the baseline kept sets for the connector-relaxation near-miss diff. With MTK they
            // come from the OSM-only replay instead (run()), since near-miss stays OSM-only.
            if (cfg.emitNearMiss && !hasOsmCopies(em))
                captureBaselineKeptSets(ag, st);

            writeBaseline(graph, cfg, outDir, st, ag);
    }

    /** The baseline's filtered working graph and the filter's verdict. */
    static final class FilteredGraph {
        final AnalysisGraph ag;
        final GravelNetworkFilter.Verdict verdict;
        FilteredGraph(AnalysisGraph ag, GravelNetworkFilter.Verdict verdict) {
            this.ag = ag;
            this.verdict = verdict;
        }
    }

    /**
     * Baseline Phases A–D on the given classifier inputs: classify, resolve connectors, filter, drop
     * orphaned connectors. {@link #runBaseline} runs it on the stored values; with MTK, {@link #run} also
     * replays it on the OSM-only copies for the connector near-miss diff.
     */
    static FilteredGraph filteredBaselineGraph(BaseGraph graph, EncodingManager em, GravelAnalysisConfig cfg,
                                               Stats st, ClassifierInputs inputs) {
            // Phase A→B: project the BaseGraph to the working AnalysisGraph (TARGET ∪ ANCHOR).
            AnalysisGraph ag = buildAnalysisGraph(graph, em, cfg, st, inputs);
            closePermit(graph, em, cfg, ag);
            st.nodes = ag.nodeCount();
            st.workingEdges = ag.edgeCount();
            LOGGER.info("Analysis graph: {} nodes, {} working edges (TARGET ∪ ANCHOR)",
                    ag.nodeCount(), ag.edgeCount());

            // STEP 3 (toggle): resolve bounded connector chains, so admitted connectors join the
            // connectivity the filter sees. No-op when disabled.
            if (cfg.enableConnectors) {
                ConnectorResolver.Result cr =
                        new ConnectorResolver(ag, cfg.connectorCostBudget).resolve();
                st.connectorChainsAdmitted = cr.corridors;
                st.connectorEdgesAdmitted = cr.admittedEdges;
                st.connectorEdgesRemoved = cr.removedEdges;
                LOGGER.info("Step 3 connectors (budget {}): admitted {} corridors ({} edges), "
                        + "dropped {} edges", cfg.connectorCostBudget, cr.corridors,
                        cr.admittedEdges, cr.removedEdges);
            }

            // Steps 1 (+2): keep gravel 2-vertex-connected to the road grid; rescue standalone
            // clusters by τ when Step 2 is on (τ = ∞ disables it).
            double tau = cfg.enableStandaloneRescue ? cfg.effectiveIslandThresholdM()
                    : Double.POSITIVE_INFINITY;
            NetworkFilter filter = NetworkFilters.create(cfg, ag, tau);
            GravelNetworkFilter.Verdict verdict = filter.analyze();
            st.prunedNotNetwork = filter.filter(verdict);
            // Output-correctness: drop admitted connectors that serve no RETAINED gravel (road-to-road
            // connectors, or connectors orphaned when their gravel was pruned) so they cannot leak into
            // qualifying output. Runs after the filter; cannot disconnect kept gravel.
            if (cfg.enableConnectors) {
                int orphans = ConnectorResolver.removeConnectorsNotServingGravel(ag);
                st.connectorEdgesRemoved += orphans;
                LOGGER.info("Step 3 connectors: dropped {} that serve no retained gravel", orphans);
            }
            return new FilteredGraph(ag, verdict);
    }

    /**
     * Capture the baseline kept-gravel way IDs + admitted-connector base-edge ids (for the
     * connector-relaxation near-miss diff). Read after the filter + orphan prune: the surviving
     * TARGET (by way) ∪ CONNECTOR (by ghEdgeId, for the per-edge marginal-connector diff).
     */
    static void captureBaselineKeptSets(AnalysisGraph ag, Stats st) {
                for (int e = 0; e < ag.edgeCount(); e++) {
                    if (ag.isRemoved(e)) continue;
                    if (ag.role(e) == EdgeRole.TARGET) st.baselineKeptTargetWays.add((long) ag.osmWayId(e));
                    else if (ag.role(e) == EdgeRole.CONNECTOR) st.baselineKeptConnectorGhEdges.add(ag.ghEdgeId(e));
                }
    }

    /** Baseline Phases E–F: group the kept ways into logical roads and write the four artifacts. */
    private static void writeBaseline(BaseGraph graph, GravelAnalysisConfig cfg, File outDir, Stats st,
                                      AnalysisGraph ag) throws java.io.IOException {
            // Phase E: contiguous same-name logical-road grouping.
            LogicalRoadGrouper.Result result =
                    new LogicalRoadGrouper(ag, cfg.requireSameRef, cfg.emitUnnamed).group();
            st.logicalRoads = result.roads.size();
            st.qualifyingWays = result.allWayIds.size();
            LOGGER.info("Phase E: {} logical roads over {} qualifying way IDs",
                    st.logicalRoads, st.qualifyingWays);

            // Phase F: emit JSON.
            if (!outDir.exists() && !outDir.mkdirs())
                throw new IllegalStateException("Could not create output directory: " + outDir.getAbsolutePath());
            GravelOutputWriter writer = new GravelOutputWriter();
            st.waysFile = new File(outDir, "qualifying_ways.json");
            st.roadsFile = new File(outDir, "logical_roads.json");
            st.attrsFile = new File(outDir, "way_attributes.json");
            st.segmentsFile = new File(outDir, "retained_segments.json");
            writer.writeQualifyingWays(st.waysFile, result);
            writer.writeLogicalRoads(st.roadsFile, result);
            writer.writeWayAttributes(st.attrsFile, result.allWayIds, st.wayAttrs, st.wayConnectivity);
            writer.writeRetainedSegments(st.segmentsFile, collectRetainedSegments(graph, ag));
            LOGGER.info("Wrote {}, {}, {} and {}", st.waysFile.getAbsolutePath(),
                    st.roadsFile.getAbsolutePath(), st.attrsFile.getAbsolutePath(),
                    st.segmentsFile.getAbsolutePath());
    }

    /** The candidate working graph plus, per analysis edge, whether it is a promoted near-miss candidate.
     *  Package-visible so the {@code why_near_miss} diagnostic can reuse the candidate projection. */
    static final class NearMissGraph {
        public final AnalysisGraph ag;
        public final boolean[] isCandidate;
        NearMissGraph(AnalysisGraph ag, boolean[] isCandidate) {
            this.ag = ag;
            this.isCandidate = isCandidate;
        }
    }

    /**
     * Near-miss ("gravel segment candidate") pass for BikeComplete. Runs over the SAME imported graph
     * as the baseline, but promotes near-miss candidates (ways that would be TARGET if their surface
     * tag were not missing — {@code predicted_surface ∈ candidateMissingSurfaces}, rural — see {@link
     * EdgeRoleClassifier#isNearMissCandidate}) to TARGET and applies the identical {@link
     * GravelNetworkFilter}. So dead-ends are still dismissed and only well-connected candidates survive.
     * Connectors are not built in this pass; the output is purely the surviving candidate ways. Emits a
     * parallel {@code near_miss_*} artifact set; the baseline output is untouched.
     */
    static void runNearMissPass(BaseGraph graph, EncodingManager em, GravelAnalysisConfig cfg, File outDir,
                                Stats st) throws java.io.IOException {
        NearMissGraph nm = buildCandidateAnalysisGraph(graph, em, cfg, st);
        AnalysisGraph ag = nm.ag;
        closePermit(graph, em, cfg, ag);
        boolean[] cand = nm.isCandidate;
        LOGGER.info("Near-miss pass: {} ANCHOR edges promoted to candidate TARGET", st.nearMissCandidateEdges);

        // Same case A/B + grid floor as baseline. Step-3 connectors are intentionally off here.
        double tau = cfg.enableStandaloneRescue ? cfg.effectiveIslandThresholdM() : Double.POSITIVE_INFINITY;
        NetworkFilter filter = NetworkFilters.create(cfg, ag, tau);
        GravelNetworkFilter.Verdict verdict = filter.analyze();
        int removed = filter.filter(verdict);
        LOGGER.info("Near-miss pass: filter dropped {} not-well-connected gravel edges (incl. candidate dead-ends)",
                removed);

        // Connectivity per surviving candidate way: through (case A) or island (case B). Read the
        // verdict before restricting the graph (the verdict arrays are indexed by analysis edge id).
        java.util.Set<Long> through = new java.util.HashSet<>();
        java.util.Set<Long> island = new java.util.HashSet<>();
        for (int e = 0; e < ag.edgeCount(); e++) {
            if (!cand[e] || ag.isRemoved(e)) continue;
            long wid = ag.osmWayId(e);
            if (verdict.keptA[e]) through.add(wid);
            else if (verdict.keptB[e]) island.add(wid);
        }
        for (Long wid : island) st.nearMissWayConnectivity.put(wid, "island");
        for (Long wid : through) st.nearMissWayConnectivity.put(wid, "through");   // through wins

        // Restrict the working graph to the surviving candidate edges so the grouper / segment / way-id
        // collection see exactly the near-miss output — not the real TARGET gravel and ANCHOR roads that
        // merely anchored the candidates (those belong to the baseline output).
        for (int e = 0; e < ag.edgeCount(); e++)
            if (!(cand[e] && !ag.isRemoved(e)))
                ag.remove(e);

        LogicalRoadGrouper.Result result =
                new LogicalRoadGrouper(ag, cfg.requireSameRef, cfg.emitUnnamed).group();
        st.nearMissWays = result.allWayIds.size();
        addMtkAttribute(graph, em, result.allWayIds, st.nearMissWayAttrs);

        GravelOutputWriter writer = new GravelOutputWriter();
        st.nearMissWaysFile = new File(outDir, "near_miss_ways.json");
        st.nearMissRoadsFile = new File(outDir, "near_miss_logical_roads.json");
        st.nearMissAttrsFile = new File(outDir, "near_miss_way_attributes.json");
        st.nearMissSegmentsFile = new File(outDir, "near_miss_retained_segments.json");
        writer.writeQualifyingWays(st.nearMissWaysFile, result);
        writer.writeLogicalRoads(st.nearMissRoadsFile, result);
        writer.writeWayAttributes(st.nearMissAttrsFile, result.allWayIds, st.nearMissWayAttrs,
                st.nearMissWayConnectivity);
        writer.writeRetainedSegments(st.nearMissSegmentsFile, collectRetainedSegments(graph, ag));
        LOGGER.info("Near-miss pass: {} candidate ways survived; wrote {}", st.nearMissWays,
                st.nearMissWaysFile.getAbsolutePath());
    }

    /**
     * Connector-relaxation near-miss pass. Re-runs the BASELINE classification + connector resolution at
     * a relaxed budget ({@code connectorCostBudget × connectorNearMissBudgetMultiplier}) and reports the
     * delta vs the baseline kept sets:
     * <ul>
     *   <li><b>stranded gravel</b> ({@code candidate_kind=connector_gravel}) — real TARGET gravel kept
     *       only with the bigger budget; it exists but the network can't reach it cheaply enough today;</li>
     *   <li><b>connector candidates</b> ({@code candidate_kind=connector_way}) — the longer/rougher
     *       connectors that did the rescuing, attributed to a stranded-gravel component; these are the
     *       ways a mapper should improve so the gravel connects within the normal budget.</li>
     * </ul>
     * Emits {@code near_miss_connector_*}. Baseline + the candidate near-miss output are untouched.
     */
    static void runConnectorNearMiss(BaseGraph graph, EncodingManager em, GravelAnalysisConfig cfg,
                                     File outDir, Stats st) throws java.io.IOException {
        Stats cst = new Stats();   // throwaway: captures per-way attrs (TARGET + CONNECTOR) at build time
        AnalysisGraph ag = buildAnalysisGraph(graph, em, cfg, cst, nearMissInputs(em));
        closePermit(graph, em, cfg, ag);
        double relaxedBudget = cfg.connectorCostBudget * cfg.connectorNearMissBudgetMultiplier;
        new ConnectorResolver(ag, relaxedBudget).resolve();
        double tau = cfg.enableStandaloneRescue ? cfg.effectiveIslandThresholdM() : Double.POSITIVE_INFINITY;
        NetworkFilter filter = NetworkFilters.create(cfg, ag, tau);
        GravelNetworkFilter.Verdict verdict = filter.analyze();
        filter.filter(verdict);
        ConnectorResolver.removeConnectorsNotServingGravel(ag);

        // Stranded gravel = relaxed-kept TARGET not kept by baseline (relaxing budget only adds
        // connectivity, so relaxed-kept ⊇ baseline-kept — the diff is the rescued gravel).
        java.util.Set<Long> stranded = new java.util.HashSet<>();
        for (int e = 0; e < ag.edgeCount(); e++) {
            if (ag.isRemoved(e) || ag.role(e) != EdgeRole.TARGET) continue;
            long wid = ag.osmWayId(e);
            if (!st.baselineKeptTargetWays.contains(wid)) stranded.add(wid);
        }

        // Connector candidates = the OVER-BUDGET glue: connector edges admitted only by the relaxed
        // budget (not in the baseline-admitted set), matched per BASE-graph edge id (ghEdgeId, stable
        // across the two graph builds). Per-edge, not per-way: a rescuing corridor often reuses a way
        // that was partially admitted in baseline, so a way-level diff wrongly empties the set (and a
        // connector frequently attaches to its gravel through ROAD segments, so a gravel-component test
        // misses it too — both produced 0). These are the ways a mapper should improve so the gravel
        // connects within the normal budget.
        java.util.Set<Long> connectorCand = new java.util.HashSet<>();
        for (int e = 0; e < ag.edgeCount(); e++) {
            if (ag.isRemoved(e) || ag.role(e) != EdgeRole.CONNECTOR) continue;
            if (!st.baselineKeptConnectorGhEdges.contains(ag.ghEdgeId(e)))
                connectorCand.add((long) ag.osmWayId(e));
        }
        st.strandedGravelWays = stranded.size();
        st.connectorCandidateWays = connectorCand.size();
        LOGGER.info("Connector near-miss (budget {} = {}×default): {} stranded gravel ways, "
                + "{} connector candidate ways", relaxedBudget, cfg.connectorNearMissBudgetMultiplier,
                st.strandedGravelWays, st.connectorCandidateWays);

        // Per-way attrs (reuse the build-time capture) + candidate_kind + connectivity.
        for (long wid : stranded)
            st.nmConnWayAttrs.put(wid, attrsWithKind(cst.wayAttrs.get(wid), "connector_gravel"));
        for (long wid : connectorCand) {
            st.nmConnWayAttrs.put(wid, attrsWithKind(cst.wayAttrs.get(wid), "connector_way"));
            st.nmConnWayConnectivity.put(wid, "connector");
        }
        for (int e = 0; e < ag.edgeCount(); e++) {
            if (ag.isRemoved(e) || ag.role(e) != EdgeRole.TARGET) continue;
            long wid = ag.osmWayId(e);
            if (stranded.contains(wid))
                st.nmConnWayConnectivity.putIfAbsent(wid, verdict.keptA[e] ? "through" : "island");
        }

        // Restrict to the output ways (stranded TARGET + connector-candidate CONNECTOR), then group + emit.
        for (int e = 0; e < ag.edgeCount(); e++) {
            if (ag.isRemoved(e)) continue;
            long wid = ag.osmWayId(e);
            boolean keep = (ag.role(e) == EdgeRole.TARGET && stranded.contains(wid))
                    || (ag.role(e) == EdgeRole.CONNECTOR && connectorCand.contains(wid));
            if (!keep) ag.remove(e);
        }
        LogicalRoadGrouper.Result result =
                new LogicalRoadGrouper(ag, cfg.requireSameRef, cfg.emitUnnamed).group();
        addMtkAttribute(graph, em, result.allWayIds, st.nmConnWayAttrs);

        GravelOutputWriter writer = new GravelOutputWriter();
        st.nmConnWaysFile = new File(outDir, "near_miss_connector_ways.json");
        st.nmConnRoadsFile = new File(outDir, "near_miss_connector_logical_roads.json");
        st.nmConnAttrsFile = new File(outDir, "near_miss_connector_way_attributes.json");
        st.nmConnSegmentsFile = new File(outDir, "near_miss_connector_retained_segments.json");
        writer.writeQualifyingWays(st.nmConnWaysFile, result);
        writer.writeLogicalRoads(st.nmConnRoadsFile, result);
        writer.writeWayAttributes(st.nmConnAttrsFile, result.allWayIds, st.nmConnWayAttrs,
                st.nmConnWayConnectivity);
        writer.writeRetainedSegments(st.nmConnSegmentsFile, collectRetainedSegments(graph, ag));
        LOGGER.info("Connector near-miss: wrote {}", st.nmConnWaysFile.getAbsolutePath());
    }

    /**
     * Near-miss {@code mtk} attribute (owner, 2026-11-20, A64: near-miss stays OSM-only, but "includes a
     * prop on what MTK says about the way"): what production routing takes from MTK on this way, read
     * off the graph wherever the MTK unit's value differs from the OSM-only copy, so the unit's own
     * selector, staleness and hazard rules decide it and nothing is re-implemented here.
     * <ul>
     *   <li>{@code paved} / {@code unpaved}: predicted_surface was changed, to ASPHALT / to something else
     *       (the road case: MTK paallyste);</li>
     *   <li>{@code ajotie} / {@code ajopolku}: gravel_scale was changed, to 1 / to 2 (the track case);</li>
     *   <li>{@code mixed}: the way's edges disagree, or only some of them were changed (MTK pieces);</li>
     *   <li>{@code none}: routing uses no MTK value on the way (no row, OSM wins, stale, hazard, or an
     *       MTK class the unit ignores: talvitie, polku).</li>
     * </ul>
     * No-op on a graph without the OSM copies (no MTK import), or where no edge carries an MTK value (the
     * sidecar was missing or unreadable), so that output is unchanged.
     * Writes slot 5 of each way's attribute array.
     */
    static void addMtkAttribute(BaseGraph graph, EncodingManager em, java.util.Set<Long> wayIds,
                                java.util.Map<Long, String[]> attrs) {
        if (!hasOsmCopies(em) || wayIds.isEmpty())
            return;
        IntEncodedValue osmWayIdEnc = em.getIntEncodedValue("osm_way_id");
        EnumEncodedValue<GravelScale> gs = em.getEnumEncodedValue(GravelScale.KEY, GravelScale.class);
        EnumEncodedValue<GravelScale> osmGs =
                em.getEnumEncodedValue(GravelImportRegistry.OSM_GRAVEL_SCALE, GravelScale.class);
        EnumEncodedValue<PredictedSurface> ps =
                em.getEnumEncodedValue(PredictedSurface.KEY, PredictedSurface.class);
        EnumEncodedValue<PredictedSurface> osmPs =
                em.getEnumEncodedValue(GravelImportRegistry.OSM_PREDICTED_SURFACE, PredictedSurface.class);
        java.util.Map<Long, String> value = new java.util.HashMap<>();
        boolean anyMtkValue = false;
        AllEdgesIterator iter = graph.getAllEdges();
        while (iter.next()) {
            String v;
            if (iter.get(ps) != iter.get(osmPs))
                v = iter.get(ps) == PredictedSurface.ASPHALT ? "paved" : "unpaved";
            else if (iter.get(gs) != iter.get(osmGs))
                v = iter.get(gs) == GravelScale.ONE ? "ajotie"
                        : iter.get(gs) == GravelScale.TWO ? "ajopolku" : "mixed";
            else
                v = "none";
            anyMtkValue |= !"none".equals(v);
            long wid = iter.get(osmWayIdEnc);
            if (wayIds.contains(wid))
                value.merge(wid, v, (a, b) -> a.equals(b) ? a : "mixed");
        }
        // No MTK value anywhere in the graph = the overlay was inactive (sidecar missing or unreadable): the
        // output stays today's, rather than claiming "none" for every way.
        if (!anyMtkValue)
            return;
        for (Long wid : wayIds) {
            String[] a = attrs.get(wid);
            if (a == null)
                continue;
            String[] withMtk = java.util.Arrays.copyOf(a, Math.max(a.length, 6));
            withMtk[5] = value.getOrDefault(wid, "none");
            attrs.put(wid, withMtk);
        }
    }

    /** Build the 5-element near-miss attr array from a 3-element build-time capture plus a kind.
     *  Slot 3 (urban_density) is null for the connector pass. */
    private static String[] attrsWithKind(String[] base, String kind) {
        if (base == null) return new String[]{null, null, null, null, kind};
        return new String[]{base[0], base[1], base[2], null, kind};
    }

    /**
     * Project the BaseGraph like {@link #buildAnalysisGraph} but, for each edge the baseline classifier
     * puts in ANCHOR, test {@link EdgeRoleClassifier#isNearMissCandidate}; a candidate is promoted to
     * TARGET and flagged. Real TARGET gravel is kept as TARGET (it anchors the candidates) but not
     * flagged; ANCHOR roads stay ANCHOR (the grid). Step-3 connectors are not built here.
     */
    static NearMissGraph buildCandidateAnalysisGraph(BaseGraph graph, EncodingManager em,
                                                     GravelAnalysisConfig cfg, Stats st) {
        // OSM-only classification (owner, 2026-11-20, A64), also when the graph carries MTK values.
        ClassifierInputs in = nearMissInputs(em);
        EdgeRoleClassifier classifier =
                EdgeRoleClassifier.create(cfg, em, in.gravelScale, in.mtbScale, in.predictedSurface);
        IntEncodedValue osmWayIdEnc = em.getIntEncodedValue("osm_way_id");
        IntEncodedValue roadNameHashEnc = em.getIntEncodedValue("road_name_hash");
        EnumEncodedValue<RoadClass> roadClassEnc =
                em.getEnumEncodedValue(RoadClass.KEY, RoadClass.class);
        EnumEncodedValue<GravelScale> gravelScaleEnc =
                em.getEnumEncodedValue(in.gravelScale, GravelScale.class);
        EnumEncodedValue<PredictedHighway> predictedHighwayEnc =
                em.getEnumEncodedValue(PredictedHighway.KEY, PredictedHighway.class);
        EnumEncodedValue<PredictedSurface> predictedSurfaceEnc =
                em.getEnumEncodedValue(in.predictedSurface, PredictedSurface.class);
        EnumEncodedValue<UrbanDensity> urbanDensityEnc = em.hasEncodedValue(UrbanDensity.KEY)
                ? em.getEnumEncodedValue(UrbanDensity.KEY, UrbanDensity.class) : null;

        AnalysisGraph.Builder builder = new AnalysisGraph.Builder();
        java.util.List<Boolean> candidateFlags = new java.util.ArrayList<>();
        AllEdgesIterator iter = graph.getAllEdges();
        while (iter.next()) {
            EdgeRole role = classifier.classify(iter);
            // Promote only ANCHOR edges: excludes already-qualifying TARGET gravel and IGNORED
            // pedestrian ways (e.g. footways). Two candidate kinds: a road whose surface tag is missing
            // (road_surface), or an untagged/rough track (track) — distinct bands, distinct styling.
            String kind = null;
            if (role == EdgeRole.ANCHOR) {
                if (classifier.isNearMissCandidate(iter)) kind = "road_surface";
                else if (classifier.isTrackCandidate(iter)) kind = "track";
            }
            boolean candidate = kind != null;
            if (candidate)
                role = EdgeRole.TARGET;
            if (role == EdgeRole.IGNORED)
                continue;
            boolean backboneAnchor = role == EdgeRole.ANCHOR
                    && cfg.backboneRoadClasses.contains(iter.get(roadClassEnc));
            if (candidate) {
                st.nearMissCandidateEdges++;
                // attrs: [gravel_scale, predicted_highway, predicted_surface, urban_density, candidate_kind]
                st.nearMissWayAttrs.putIfAbsent((long) iter.get(osmWayIdEnc), new String[]{
                        iter.get(gravelScaleEnc).toString(), iter.get(predictedHighwayEnc).toString(),
                        iter.get(predictedSurfaceEnc).toString(),
                        urbanDensityEnc == null ? null : iter.get(urbanDensityEnc).toString(),
                        kind});
            }
            Object refVal = iter.getValue(STREET_REF);
            builder.addEdge(iter.getEdge(), iter.getBaseNode(), iter.getAdjNode(), role,
                    iter.getDistance(), iter.get(osmWayIdEnc), iter.getName(),
                    refVal == null ? null : refVal.toString(), iter.get(roadNameHashEnc), backboneAnchor);
            candidateFlags.add(candidate);
        }
        AnalysisGraph ag = builder.build(graph.getNodes());
        boolean[] isCandidate = new boolean[candidateFlags.size()];
        for (int i = 0; i < isCandidate.length; i++) isCandidate[i] = candidateFlags.get(i);
        return new NearMissGraph(ag, isCandidate);
    }

    /** Bootstrap with urban_density disabled (the baseline import). Used by the diagnostic tests. */
    static TrailmapGraphHopper buildAndImport(String pbf, String graphLocation) {
        return buildAndImport(pbf, graphLocation, 0);
    }

    /**
     * Bootstrap a dedicated, routing-decoupled analysis graph and import the PBF.
     *
     * @param urbanDensityThreads when &gt; 0, enables the standard GraphHopper {@code urban_density}
     *        calculation (adds the encoded value and computes rural/residential/city at import) — needed
     *        by the near-miss pass to drop urban asphalt streets that merely lack a surface tag. 0 = off.
     *        Enabling it does not change any other encoded value, so the baseline classification (and its
     *        output) is identical; but it does change the encoded-value set, so a graph cache built
     *        without it must be rebuilt.
     */
    static TrailmapGraphHopper buildAndImport(String pbf, String graphLocation, int urbanDensityThreads) {
        // 6000 = GraphHopper's default residential sensitivity (the diagnostic only loads, so this is
        // irrelevant there; a fresh near-miss import passes the tightened value via the 4-arg overload).
        return buildAndImport(pbf, graphLocation, urbanDensityThreads, 6000);
    }

    /**
     * @param residentialSensitivity {@code graph.urban_density.residential_sensitivity} for the import
     *        (lower = stricter residential detection); only used when {@code urbanDensityThreads > 0}.
     */
    static TrailmapGraphHopper buildAndImport(String pbf, String graphLocation, int urbanDensityThreads,
                                              double residentialSensitivity) {
        return buildAndImport(pbf, graphLocation, urbanDensityThreads, residentialSensitivity, "");
    }

    /**
     * @param mtkFile the MTK sidecar ({@link GravelAnalysisConfig#mtkFile}); empty = today's import. Set, the
     *        import also runs the production MTK unit and stores the OSM-only copies (see
     *        {@link #MTK_ENCODED_VALUES}). Only a fresh import reads it: a loaded cache keeps its own values.
     */
    static TrailmapGraphHopper buildAndImport(String pbf, String graphLocation, int urbanDensityThreads,
                                              double residentialSensitivity, String mtkFile) {
        GraphHopperConfig config = new GraphHopperConfig();
        config.putObject("datareader.file", pbf);
        config.putObject("graph.location", graphLocation);
        config.putObject("graph.encoded_values", mtkFile == null || mtkFile.isEmpty()
                ? ENCODED_VALUES : ENCODED_VALUES + ", " + MTK_ENCODED_VALUES + mtkFile);
        // GraphHopper requires this be set explicitly (empty = exclude nothing). We keep all
        // highways so service/track dead-ends are present for Phase C to classify and prune.
        config.putObject("import.osm.ignored_highways", "");
        // Urban density (standard GraphHopper post-import calc): threads > 0 both adds the encoded value
        // and runs the rural/residential/city classification. RoadClass + RoadClassLink (its inputs) are
        // already present. residential_sensitivity is tightened (below GH's 6000) so rural hamlets stay
        // RURAL; radius/city defaults are GraphHopper's.
        if (urbanDensityThreads > 0) {
            config.putObject("graph.urban_density.threads", urbanDensityThreads);
            config.putObject("graph.urban_density.residential_sensitivity", residentialSensitivity);
        }
        // No CH/LM (we never route), no elevation (irrelevant to connectivity), keep every
        // component (we do our own size accounting). A constant-speed dummy profile satisfies
        // init()'s ≥1-profile rule and the per-profile weighting needed by subnetwork prep;
        // it is never used for routing.
        config.setProfiles(Collections.singletonList(dummyProfile()));
        config.putObject("prepare.min_network_size", 0);

        TrailmapGraphHopper hopper = new TrailmapGraphHopper();
        // the Trailmap registry plus the OSM-only copies (requested only with an MTK file)
        hopper.setImportRegistry(new GravelImportRegistry());
        hopper.init(config);
        try {
            hopper.importOrLoad();
        } catch (RuntimeException e) {
            if (indicatesWayIdOverflow(e))
                throw new IllegalStateException(
                        "OSM way ID exceeds the 31-bit osm_way_id encoded value during import. "
                        + "Today's OSM way IDs fit in 31 bits; if this fires, osm_way_id must be widened "
                        + "(e.g. a Trailmap 40-bit IntEncodedValue variant) before re-importing.", e);
            throw e;
        }
        return hopper;
    }

    /** A trivial constant-speed custom profile: enough to satisfy init() and weighting prep. */
    private static Profile dummyProfile() {
        CustomModel cm = new CustomModel();
        cm.addToSpeed(Statement.If("true", Statement.Op.LIMIT, "60"));
        Profile p = new Profile("gravel_analysis");
        p.setCustomModel(cm);
        return p;
    }

    private static boolean indicatesWayIdOverflow(Throwable e) {
        for (Throwable t = e; t != null; t = t.getCause()) {
            String m = t.getMessage();
            if (t instanceof ArithmeticException && m != null && m.contains("overflow"))
                return true;
            if (m != null && m.contains("osm_way_id"))
                return true;
        }
        return false;
    }

    /**
     * Collect, per OSM way, the retained gravel edges as their two junction (tower-node)
     * coordinates [latA, lonA, latB, lonB], rounded to 7 decimals (= OSM precision). A way with
     * only some segments retained appears with just those segments — partial-way output. Downstream
     * matches these coords to OSM node ids / cuts the way's linestring (GraphHopper drops OSM node
     * ids at import, so coordinates are the interchange).
     */
    private static java.util.Map<Long, java.util.List<double[]>> collectRetainedSegments(
            BaseGraph graph, AnalysisGraph ag) {
        java.util.Map<Long, java.util.List<double[]>> segs =
                new java.util.TreeMap<>();
        for (int e = 0; e < ag.edgeCount(); e++) {
            if (ag.isRemoved(e)
                    || (ag.role(e) != EdgeRole.TARGET && ag.role(e) != EdgeRole.CONNECTOR)) continue;
            com.graphhopper.util.PointList pts = graph.getEdgeIteratorState(ag.ghEdgeId(e), ag.nodeB(e))
                    .fetchWayGeometry(com.graphhopper.util.FetchMode.TOWER_ONLY);
            int last = pts.size() - 1;
            double[] seg = {round7(pts.getLat(0)), round7(pts.getLon(0)),
                    round7(pts.getLat(last)), round7(pts.getLon(last))};
            segs.computeIfAbsent((long) ag.osmWayId(e), k -> new java.util.ArrayList<>()).add(seg);
        }
        return segs;
    }

    private static double round7(double v) {
        return Math.round(v * 1e7) / 1e7;
    }

    /**
     * Tag each retained OSM way as {@code "through"} (has a case-A edge: 2-vertex-connected to the
     * road grid — a through-route you can ride into and out of) or {@code "island"} (only case-B
     * edges: a standalone gravel cluster rescued by τ — a loop reached from a single point). A way
     * carrying both kinds is "through" (it does reach the grid); such ways are counted separately.
     */
    private static void collectConnectivity(AnalysisGraph ag, GravelNetworkFilter.Verdict v,
                                            boolean[] neededConnector, Stats st) {
        java.util.Set<Long> hasThrough = new java.util.HashSet<>();
        java.util.Set<Long> hasIsland = new java.util.HashSet<>();
        java.util.Set<Long> hasNeededConn = new java.util.HashSet<>();
        java.util.Set<Long> hasRedundantConn = new java.util.HashSet<>();
        for (int e = 0; e < ag.edgeCount(); e++) {
            if (ag.isRemoved(e)) continue;
            long wid = ag.osmWayId(e);
            if (ag.role(e) == EdgeRole.TARGET) {
                if (v.keptA[e]) hasThrough.add(wid);
                else if (v.keptB[e]) hasIsland.add(wid);
            } else if (ag.role(e) == EdgeRole.CONNECTOR) {
                // surviving CONNECTOR = admitted by the resolver; needed (bridge) vs redundant (loop).
                if (neededConnector == null || neededConnector[e]) hasNeededConn.add(wid);
                else hasRedundantConn.add(wid);
            }
        }
        // Precedence (lowest first; later puts win): redundant connector < connector < island < through.
        for (Long wid : hasRedundantConn) st.wayConnectivity.put(wid, "connector_redundant");
        for (Long wid : hasNeededConn) st.wayConnectivity.put(wid, "connector");
        for (Long wid : hasIsland) {
            if (hasThrough.contains(wid)) st.mixedConnectivityWays++;
            else st.wayConnectivity.put(wid, "island");
        }
        for (Long wid : hasThrough) st.wayConnectivity.put(wid, "through");
    }

    /**
     * V2 input rule (owner 2026-11-26: for gravel, "access=permit also "no""): every analysis edge the import marked
     * {@link GravelPermitParser#KEY} (a way with effective bicycle access permit, or the barrier edge of a permit gate)
     * is removed before connectors are resolved, so it joins nothing. The legacy filter's input is unchanged. Returns
     * the number of edges removed.
     */
    static int closePermit(BaseGraph graph, EncodingManager em, GravelAnalysisConfig cfg, AnalysisGraph ag) {
        if (cfg.filterAlgorithm != GravelAnalysisConfig.FilterAlgorithm.V2)
            return 0;
        if (!em.hasEncodedValue(GravelPermitParser.KEY))
            throw new IllegalStateException("the V2 filter needs " + GravelPermitParser.KEY + " in the graph: re-import "
                    + "the analysis graph (a cache built before 2026-11-30 does not carry it)");
        BooleanEncodedValue permit = em.getBooleanEncodedValue(GravelPermitParser.KEY);
        int removed = 0;
        for (int e = 0; e < ag.edgeCount(); e++) {
            if (ag.isRemoved(e)) continue;
            if (graph.getEdgeIteratorState(ag.ghEdgeId(e), Integer.MIN_VALUE).get(permit)) {
                ag.remove(e);
                removed++;
            }
        }
        LOGGER.info("V2 input: closed {} permit edges (ways and gates with effective bicycle access permit)", removed);
        return removed;
    }

    /** Phase A→B: single pass over all edges, classify, keep TARGET ∪ ANCHOR. */
    static AnalysisGraph buildAnalysisGraph(BaseGraph graph, EncodingManager em,
                                            GravelAnalysisConfig cfg, Stats st) {
        return buildAnalysisGraph(graph, em, cfg, st, ROUTING_INPUTS);
    }

    /** As {@link #buildAnalysisGraph(BaseGraph, EncodingManager, GravelAnalysisConfig, Stats)}, classifying
     *  from the given gravel_scale / mtb_scale / predicted_surface encoded values. */
    static AnalysisGraph buildAnalysisGraph(BaseGraph graph, EncodingManager em,
                                            GravelAnalysisConfig cfg, Stats st, ClassifierInputs in) {
        EdgeRoleClassifier classifier =
                EdgeRoleClassifier.create(cfg, em, in.gravelScale, in.mtbScale, in.predictedSurface);
        IntEncodedValue osmWayIdEnc = em.getIntEncodedValue("osm_way_id");
        IntEncodedValue roadNameHashEnc = em.getIntEncodedValue("road_name_hash");
        EnumEncodedValue<RoadClass> roadClassEnc =
                em.getEnumEncodedValue(RoadClass.KEY, RoadClass.class);
        EnumEncodedValue<GravelScale> gravelScaleEnc =
                em.getEnumEncodedValue(in.gravelScale, GravelScale.class);
        EnumEncodedValue<MtbScale> mtbScaleEnc = em.getEnumEncodedValue(in.mtbScale, MtbScale.class);
        EnumEncodedValue<PredictedHighway> predictedHighwayEnc =
                em.getEnumEncodedValue(PredictedHighway.KEY, PredictedHighway.class);
        EnumEncodedValue<PredictedSurface> predictedSurfaceEnc =
                em.getEnumEncodedValue(in.predictedSurface, PredictedSurface.class);

        AnalysisGraph.Builder builder = new AnalysisGraph.Builder();
        java.util.List<Double> connectorWeights = new java.util.ArrayList<>();
        AllEdgesIterator iter = graph.getAllEdges();
        while (iter.next()) {
            EdgeRole role = classifier.classify(iter);
            boolean backboneAnchor = role == EdgeRole.ANCHOR
                    && cfg.backboneRoadClasses.contains(iter.get(roadClassEnc));
            // STEP 3 candidate = a near-Target gravel way (gravel_scale just below Target, by band),
            // that is neither Target nor real-road backbone. The connector pre-pass resolves which
            // weighted corridors are admitted into connectivity; the rest are dropped.
            if (cfg.enableConnectors && role != EdgeRole.TARGET && !backboneAnchor
                    && classifier.isConnectorCandidate(iter))
                role = EdgeRole.CONNECTOR;
            if (role == EdgeRole.IGNORED) {
                st.ignoredEdges++;
                continue;
            }

            double connWeight = 0;
            if (role == EdgeRole.TARGET) {
                st.targetEdges++;
                // Capture styling attributes once per way (a way's edges share its OSM tags).
                st.wayAttrs.putIfAbsent((long) iter.get(osmWayIdEnc), new String[]{
                        iter.get(gravelScaleEnc).toString(), iter.get(predictedHighwayEnc).toString(),
                        iter.get(predictedSurfaceEnc).toString()});
            } else if (role == EdgeRole.CONNECTOR) {
                st.connectorEdges++;
                connWeight = cfg.connectorWeight(iter.get(gravelScaleEnc), iter.get(mtbScaleEnc));
                // Connectors are emitted too (distinct connectivity tag) — capture their attrs.
                st.wayAttrs.putIfAbsent((long) iter.get(osmWayIdEnc), new String[]{
                        iter.get(gravelScaleEnc).toString(), iter.get(predictedHighwayEnc).toString(),
                        iter.get(predictedSurfaceEnc).toString()});
            } else {
                st.anchorEdges++;
            }

            // Real-road backbone: an ANCHOR edge of a drivable/cycleway class anchors a non-dead-end.
            boolean backbone = backboneAnchor;
            Object refVal = iter.getValue(STREET_REF);
            builder.addEdge(iter.getEdge(), iter.getBaseNode(), iter.getAdjNode(), role,
                    iter.getDistance(), iter.get(osmWayIdEnc), iter.getName(),
                    refVal == null ? null : refVal.toString(), iter.get(roadNameHashEnc), backbone);
            connectorWeights.add(connWeight);
        }
        LOGGER.info("Role classification: {} TARGET, {} ANCHOR, {} IGNORED, {} CONNECTOR candidate",
                st.targetEdges, st.anchorEdges, st.ignoredEdges, st.connectorEdges);
        AnalysisGraph ag = builder.build(graph.getNodes());
        for (int i = 0; i < connectorWeights.size(); i++)
            ag.setConnectorWeight(i, connectorWeights.get(i));
        return ag;
    }

    private GravelSegmentTool() {
    }
}
