package com.graphhopper.trailmap.analysis.gravel;

import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.trailmap.TrailmapGraphHopper;
import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.prune.ConnectorResolver;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilter;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilterV2;
import com.graphhopper.trailmap.analysis.gravel.prune.V2Info;
import com.graphhopper.util.FetchMode;
import com.graphhopper.util.PointList;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * THE FLOOR MEASUREMENT the owner picks the block floor from (spec §8.6). Two clearly separate
 * things, never mixed:
 *
 * <ol>
 *   <li><b>Structural inventory</b> — every road biconnected block by its own road length, in bins,
 *       with the largest block of each component INCLUDED (an isolated 6 km ring's largest block is
 *       exactly a structure legacy accepts and a 10 km floor rejects), the dominant national block
 *       reported separately, and — per candidate floor — the road components that have NO block above
 *       that floor at all (ferry islands, isolated networks) with their gravel content.</li>
 *   <li><b>Actual output delta per candidate floor</b> — V2 with all steps on, diffed against legacy,
 *       in the §8.3 categories. This is the cumulative effect of the whole grid at that floor, NOT an
 *       attribution to any histogram bin.</li>
 * </ol>
 *
 * <p>Run: {@code bash gravel-viz/floor_report.sh <pbf> [graph-cache]}. Writes {@code <out>/floor/}.</p>
 */
class GravelFloorReportTest {

    private static final String DATA = "/Users/suomimar/Dropbox/dev/map-server/routing_v2/data";
    private static final double[] BINS = {500, 1000, 2000, 3000, 5000, 10_000, 20_000, 50_000};
    /** Isolated-component stratum: report the biggest, not the tens of thousands of driveway stubs. */
    private static final int TOP_ISOLATED = 200;
    private static final double MIN_ISOLATED_ROAD_M = 1000;
    private static final double MIN_ISOLATED_GRAVEL_M = 500;

    @Test
    void measureFloors() throws Exception {
        DiagConfig d = DiagConfig.fromSystemProperties();
        assumeTrue(d.pbfExists(), "PBF " + d.pbf + " not present — skipping");

        double[] candidates = parseFloors(DiagConfig.str("gravel.floor.candidates", "5000,10000,20000"));
        File out = new File(DiagConfig.str("gravel.compare.out", DATA + "/gravel-compare"), "floor");
        Files.createDirectories(out.toPath());
        double tau = d.tau();
        double access = d.cfg.accessMinComponentCyclicRoadM;

        System.out.println("\n################  FLOOR REPORT  ################");
        System.out.println(d.effectiveSettings());
        System.out.println("[settings] candidate floors " + Arrays.toString(candidates) + " out=" + out);

        TrailmapGraphHopper hopper = GravelSegmentTool.buildAndImport(d.pbf, d.graph,
                d.cfg.emitNearMiss ? d.cfg.urbanDensityThreads : 0, d.cfg.urbanDensityResidentialSensitivity);
        try {
            BaseGraph graph = hopper.getBaseGraph();
            EncodingManager em = hopper.getEncodingManager();
            AnalysisGraph ag = GravelSegmentTool.buildAnalysisGraph(graph, em, d.cfg,
                    new GravelSegmentTool.Stats());
            if (d.cfg.enableConnectors) new ConnectorResolver(ag, d.cfg.connectorCostBudget).resolve();

            GravelNetworkFilter.Verdict legacy =
                    new GravelNetworkFilter(ag, tau, d.cfg.gridMinComponentCoreLenM).analyze();
            // The block decomposition itself does not depend on the floor — only which blocks qualify
            // does — so ONE V2 verdict is enough for the whole structural inventory.
            double trunk = d.cfg.v2TrunkM, ratio = d.cfg.v2OutAndBackRatio;
            GravelNetworkFilter.Verdict base = new GravelNetworkFilterV2(ag, tau, 0, access, trunk, ratio)
                    .analyze();

            inventory(graph, ag, base, legacy, candidates, out);
            perFloorDelta(graph, ag, legacy, candidates, tau, access, trunk, ratio, out);
        } finally {
            hopper.close();
        }
        System.out.println("[floor] wrote " + out);
        System.out.println("################################################################\n");
    }

    // ------------------------------------------------------------------ 1. structural inventory

    private void inventory(BaseGraph graph, AnalysisGraph ag, GravelNetworkFilter.Verdict base,
                           GravelNetworkFilter.Verdict legacy, double[] candidates, File out)
            throws IOException {
        V2Info info = base.v2;
        AlgoDelta.RoadFacts rf = AlgoDelta.roadFacts(ag, base);
        int m = ag.edgeCount();

        // Per block: length, edge count, and its road component.
        Map<Integer, double[]> block = new LinkedHashMap<>();      // id -> {lenM, edges, compRoot, sampleEdge}
        for (int e = 0; e < m; e++) {
            int b = info.roadBlockId[e];
            if (b < 0) continue;
            double[] rec = block.get(b);
            if (rec == null) {
                rec = new double[]{info.roadBlockLenM[e], 0, -1, e};
                block.put(b, rec);
            }
            rec[1]++;
        }
        // Component totals (the component id is recomputed per road edge by AlgoDelta.roadFacts).
        Map<Integer, double[]> comp = new LinkedHashMap<>();        // root -> {roadM, cyclicRoadM, gravelM}
        for (int e = 0; e < m; e++) {
            if (rf.compId[e] < 0) continue;
            double[] rec = comp.get(rf.compId[e]);
            if (rec == null) {
                rec = new double[]{0, rf.compCyclicLenM[e], 0};
                comp.put(rf.compId[e], rec);
            }
            rec[0] += ag.lengthM(e);
        }
        for (int e = 0; e < m; e++) {
            int b = info.roadBlockId[e];
            if (b < 0) continue;
            block.get(b)[2] = rf.compId[e];
        }
        // Largest block per component.
        Map<Integer, Integer> largestOfComp = new HashMap<>();
        for (Map.Entry<Integer, double[]> en : block.entrySet()) {
            int root = (int) en.getValue()[2];
            Integer cur = largestOfComp.get(root);
            if (cur == null || block.get(cur)[0] < en.getValue()[0]) largestOfComp.put(root, en.getKey());
        }
        // Gravel metres inside each road component: attribute a gravel edge to a road component it
        // touches (any endpoint). Used only for the isolated-component stratum.
        Map<Integer, Double> gravelInComp = new HashMap<>();
        for (int e = 0; e < m; e++) {
            if (!base.gravel[e]) continue;
            int root = touchingRoadComp(ag, base, rf, e);
            if (root >= 0) gravelInComp.merge(root, ag.lengthM(e), Double::sum);
        }

        try (PrintWriter w = new PrintWriter(new File(out, "block_inventory.csv"), StandardCharsets.UTF_8)) {
            w.println("bin_upper_m,blocks,loop_structures,total_road_m,loop_structure_road_m,"
                    + "largest_in_component_count");
            double lower = 0;
            for (double up : BINS) {
                w.println(binRow(block, largestOfComp, lower, up));
                lower = up;
            }
            w.println(binRow(block, largestOfComp, lower, Double.MAX_VALUE));
        }

        // The dominant national block, summarised separately (it dwarfs every bin).
        int biggest = -1;
        for (Map.Entry<Integer, double[]> en : block.entrySet())
            if (biggest < 0 || en.getValue()[0] > block.get(biggest)[0]) biggest = en.getKey();
        try (PrintWriter w = new PrintWriter(new File(out, "block_summary.txt"), StandardCharsets.UTF_8)) {
            double totalRoad = 0, totalLoopRoad = 0;
            int loops = 0;
            for (double[] rec : block.values()) {
                totalRoad += rec[0];
                if (rec[1] >= 2) {
                    loops++;
                    totalLoopRoad += rec[0];
                }
            }
            w.printf(Locale.ROOT, "road blocks: %d (of which loop structures: %d)%n", block.size(), loops);
            w.printf(Locale.ROOT, "road metres in blocks: %.0f (in loop structures: %.0f)%n",
                    totalRoad, totalLoopRoad);
            w.printf(Locale.ROOT, "road components: %d%n", comp.size());
            if (biggest >= 0)
                w.printf(Locale.ROOT, "DOMINANT block #%d: %.0f m of road over %.0f edges — this is the "
                                + "national network; every candidate floor keeps it.%n",
                        biggest, block.get(biggest)[0], block.get(biggest)[1]);
            w.println();
            w.println("A block is one biconnected piece of the ROAD graph with all gravel removed: a piece");
            w.println("in which every road lies on loops with every other road in the piece. A ring is one");
            w.println("block of its own circumference; a town street grid is normally one block; a town cut");
            w.println("in two by a single river bridge is TWO blocks, measured separately.");
        }

        // Per candidate floor: components with NO block above the floor at all.
        Map<Integer, double[]> centroids = componentCentroids(graph, ag, base, rf);
        try (PrintWriter w = new PrintWriter(new File(out, "isolated_components.csv"), StandardCharsets.UTF_8)) {
            w.println("# Road components with NO block above the floor: their gravel is judged by tau");
            w.println("# alone, and an access stick into them survives only if the component holds at least");
            w.println("# the access threshold of road ON LOOPS. Listed: the " + TOP_ISOLATED + " with the most");
            w.println("# gravel per floor, among components holding >= " + (int) MIN_ISOLATED_ROAD_M
                    + " m of road or >= " + (int) MIN_ISOLATED_GRAVEL_M + " m of gravel (the rest are");
            w.println("# driveway-sized fragments: " + comp.size() + " road components exist in total).");
            w.println("floor_m,component_id,total_road_m,cyclic_road_m,largest_block_m,gravel_m,"
                    + "centroid_lat,centroid_lon");
            for (double floor : candidates) {
                List<Map.Entry<Integer, double[]>> rows = new ArrayList<>();
                for (Map.Entry<Integer, double[]> en : comp.entrySet()) {
                    Integer lb = largestOfComp.get(en.getKey());
                    double largest = lb == null ? 0 : block.get(lb)[0];
                    boolean cyclic = lb != null && block.get(lb)[1] >= 2;
                    if (cyclic && largest >= floor) continue;          // has a qualifying block
                    double gravel = gravelInComp.getOrDefault(en.getKey(), 0.0);
                    if (en.getValue()[0] < MIN_ISOLATED_ROAD_M && gravel < MIN_ISOLATED_GRAVEL_M) continue;
                    rows.add(en);
                }
                rows.sort((a, b) -> Double.compare(gravelInComp.getOrDefault(b.getKey(), 0.0),
                        gravelInComp.getOrDefault(a.getKey(), 0.0)));
                int n = 0;
                for (Map.Entry<Integer, double[]> en : rows) {
                    if (n++ >= TOP_ISOLATED) break;
                    Integer lb = largestOfComp.get(en.getKey());
                    double largest = lb == null ? 0 : block.get(lb)[0];
                    double[] c = centroids.getOrDefault(en.getKey(), new double[]{0, 0});
                    w.printf(Locale.ROOT, "%.0f,%d,%.0f,%.0f,%.0f,%.0f,%.5f,%.5f%n", floor, en.getKey(),
                            en.getValue()[0], en.getValue()[1], largest,
                            gravelInComp.getOrDefault(en.getKey(), 0.0), c[0], c[1]);
                }
                System.out.printf(Locale.ROOT, "[floor] %.0f m: %d road components have no qualifying "
                        + "block (listing the %d with the most gravel)%n", floor, rows.size(),
                        Math.min(TOP_ISOLATED, rows.size()));
            }
        }
    }

    private String binRow(Map<Integer, double[]> block, Map<Integer, Integer> largestOfComp,
                          double lower, double upper) {
        int n = 0, loops = 0, largest = 0;
        double road = 0, loopRoad = 0;
        for (Map.Entry<Integer, double[]> en : block.entrySet()) {
            double len = en.getValue()[0];
            if (len < lower || len >= upper) continue;
            n++;
            road += len;
            if (en.getValue()[1] >= 2) {
                loops++;
                loopRoad += len;
            }
            if (en.getKey().equals(largestOfComp.get((int) en.getValue()[2]))) largest++;
        }
        return String.format(Locale.ROOT, "%s,%d,%d,%.0f,%.0f,%d",
                upper == Double.MAX_VALUE ? "inf" : String.format(Locale.ROOT, "%.0f", upper),
                n, loops, road, loopRoad, largest);
    }

    private int touchingRoadComp(AnalysisGraph ag, GravelNetworkFilter.Verdict v, AlgoDelta.RoadFacts rf, int e) {
        for (int node : new int[]{ag.nodeA(e), ag.nodeB(e)})
            for (int i = ag.adjBegin(node); i < ag.adjEnd(node); i++) {
                int n = ag.adjEdge(i);
                if (v.road[n] && rf.compId[n] >= 0) return rf.compId[n];
            }
        return -1;
    }

    /** One representative point per road component, from a single pass over the edges. */
    private Map<Integer, double[]> componentCentroids(BaseGraph graph, AnalysisGraph ag,
                                                      GravelNetworkFilter.Verdict v, AlgoDelta.RoadFacts rf) {
        Map<Integer, double[]> out = new HashMap<>();
        for (int e = 0; e < ag.edgeCount(); e++) {
            int root = v.road[e] ? rf.compId[e] : -1;
            if (root < 0 || out.containsKey(root)) continue;
            PointList p = graph.getEdgeIteratorState(ag.ghEdgeId(e), ag.nodeB(e))
                    .fetchWayGeometry(FetchMode.TOWER_ONLY);
            out.put(root, new double[]{p.getLat(0), p.getLon(0)});
        }
        return out;
    }

    // ------------------------------------------------------------------ 2. actual delta per floor

    private void perFloorDelta(BaseGraph graph, AnalysisGraph ag, GravelNetworkFilter.Verdict legacy,
                               double[] candidates, double tau, double access, double trunk, double ratio,
                               File out)
            throws IOException {
        try (PrintWriter w = new PrintWriter(new File(out, "floor_delta.md"), StandardCharsets.UTF_8)) {
            w.println("# What each candidate floor actually does to the output");
            w.println();
            w.println("Legacy is the fixed reference. V2 runs as configured (access, trunk and out-and-back ratio");
            w.println("from the config). Metres are gravel metres. This is the cumulative effect of the whole");
            w.println("grid at that floor — it is NOT an attribution to a histogram bin.");
            w.println();
            w.println("| floor | " + String.join(" | ", AlgoDelta.CATEGORIES) + " |");
            w.println("|---|" + "---:|".repeat(AlgoDelta.CATEGORIES.length));

            Map<Double, List<String>> topBlocks = new LinkedHashMap<>();
            for (double floor : candidates) {
                GravelNetworkFilter.Verdict v =
                        new GravelNetworkFilterV2(ag, tau, floor, access, trunk, ratio).analyze();

                Map<String, double[]> agg = new LinkedHashMap<>();     // cat -> {edges, metres}
                for (String c : AlgoDelta.CATEGORIES) agg.put(c, new double[2]);
                for (int e = 0; e < ag.edgeCount(); e++) {
                    String cat = AlgoDelta.categorise(ag, legacy, v, tau, e);
                    if (cat == null) continue;
                    agg.get(cat)[0]++;
                    agg.get(cat)[1] += ag.lengthM(e);
                }
                StringBuilder row = new StringBuilder(String.format(Locale.ROOT, "| %.0f m |", floor));
                for (String c : AlgoDelta.CATEGORIES)
                    row.append(String.format(Locale.ROOT, " %.0f m (%d) |", agg.get(c)[1], (int) agg.get(c)[0]));
                w.println(row);
                topBlocks.put(floor, largestDeGridded(graph, ag, legacy, v, 30));
                System.out.printf(Locale.ROOT, "[floor] %.0f m: lost %.0f m, relabelled %.0f m, gained %.0f m%n",
                        floor, agg.get(AlgoDelta.LOST_THROUGH_DEBLOCKED)[1],
                        agg.get(AlgoDelta.THROUGH_TO_ISLAND)[1],
                        agg.get(AlgoDelta.GAINED_ISLAND)[1]);
            }

            for (Map.Entry<Double, List<String>> en : topBlocks.entrySet()) {
                w.println();
                w.printf(Locale.ROOT, "## The 30 largest road structures that stop anchoring at %.0f m%n",
                        en.getKey());
                w.println();
                w.println("\"Dependent gravel\" is gravel that was a through-route under legacy and is not "
                        + "one under V2, attributed once to a de-gridded **loop structure** it touches "
                        + "(single road bridges are not counted as the reason).");
                w.println();
                w.println("| road length | edges | dependent gravel | sample way | centroid |");
                w.println("|---:|---:|---:|---|---|");
                for (String line : en.getValue()) w.println(line);
            }
        }
    }

    /** The n biggest road blocks that anchor under legacy and no longer do, as markdown rows. */
    private List<String> largestDeGridded(BaseGraph graph, AnalysisGraph ag,
                                          GravelNetworkFilter.Verdict legacy,
                                          GravelNetworkFilter.Verdict v, int n) {
        V2Info info = v.v2;
        boolean[] blockCyclic = AlgoDelta.roadFacts(ag, v).blockCyclic;
        Map<Integer, double[]> blocks = new LinkedHashMap<>();   // id -> {lenM, edges, sampleEdge}
        for (int e = 0; e < ag.edgeCount(); e++) {
            if (!legacy.gridEdge[e] || v.gridEdge[e] || info.roadBlockId[e] < 0) continue;
            if (!blockCyclic[e]) continue;                       // structures, not single bridges
            double[] rec = blocks.get(info.roadBlockId[e]);
            if (rec == null) {
                rec = new double[]{info.roadBlockLenM[e], 0, e};
                blocks.put(info.roadBlockId[e], rec);
            }
            rec[1]++;
        }
        // Gravel that depended on each block: gravel kept by legacy, dropped or relabelled by V2, whose
        // endpoint sits on the block.
        Map<Integer, Double> dependent = new HashMap<>();
        for (int e = 0; e < ag.edgeCount(); e++) {
            if (!legacy.keptA[e] || v.keptA[e]) continue;         // lost its through-route
            int hit = firstDeGriddedBlockAt(ag, v, blocks, ag.nodeA(e));
            if (hit < 0) hit = firstDeGriddedBlockAt(ag, v, blocks, ag.nodeB(e));
            if (hit >= 0) dependent.merge(hit, ag.lengthM(e), Double::sum);   // attributed ONCE
        }
        List<Map.Entry<Integer, double[]>> sorted = new ArrayList<>(blocks.entrySet());
        sorted.sort((a, b) -> Double.compare(b.getValue()[0], a.getValue()[0]));
        List<String> rows = new ArrayList<>();
        for (Map.Entry<Integer, double[]> en : sorted) {
            if (rows.size() >= n) break;
            int sample = (int) en.getValue()[2];
            PointList p = graph.getEdgeIteratorState(ag.ghEdgeId(sample), ag.nodeB(sample))
                    .fetchWayGeometry(FetchMode.TOWER_ONLY);
            rows.add(String.format(Locale.ROOT,
                    "| %.0f m | %.0f | %.0f m | [way %d](https://www.openstreetmap.org/way/%d) | `%.5f,%.5f` |",
                    en.getValue()[0], en.getValue()[1], dependent.getOrDefault(en.getKey(), 0.0),
                    ag.osmWayId(sample), ag.osmWayId(sample), p.getLat(0), p.getLon(0)));
        }
        return rows;
    }

    /** The first de-gridded block incident to a vertex, or -1. */
    private int firstDeGriddedBlockAt(AnalysisGraph ag, GravelNetworkFilter.Verdict v,
                                      Map<Integer, double[]> blocks, int node) {
        for (int i = ag.adjBegin(node); i < ag.adjEnd(node); i++) {
            int r = ag.adjEdge(i);
            if (v.road[r] && blocks.containsKey(v.v2.roadBlockId[r])) return v.v2.roadBlockId[r];
        }
        return -1;
    }

    private static double[] parseFloors(String csv) {
        String[] parts = csv.split(",");
        double[] out = new double[parts.length];
        for (int i = 0; i < parts.length; i++) out[i] = Double.parseDouble(parts[i].trim());
        return out;
    }
}
