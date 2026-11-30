package com.graphhopper.trailmap.analysis.gravel;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.node.ArrayNode;
import com.fasterxml.jackson.databind.node.ObjectNode;
import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.trailmap.TrailmapGraphHopper;
import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.prune.ConnectorResolver;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilter;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilterV2;
import com.graphhopper.trailmap.analysis.gravel.prune.V2Info;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRole;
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
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.TreeSet;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * PRODUCTISED COMPARISON — legacy vs V2 on a real extract (spec §8.2–§8.4).
 *
 * <p>Run it: {@code bash gravel-viz/compare_algos.sh <pbf> [floor]}. One import, one analysis graph,
 * one connector resolution; then two verdicts on the same un-filtered graph:</p>
 *
 * <pre>
 *   L   legacy at its own floor (gravel.grid_min_component_core_len_m, 3000)
 *   V   V2 (b5), chosen floor, cfg access / trunk / out-and-back ratio → the candidate
 * </pre>
 *
 * <p>port5: the W54 step variants (V0 refactor guard, Vg, Vc) were removed with the W54/W55 V2; b5 has no
 * steps to switch off and does not reduce to legacy at floor 0.</p>
 *
 * <p>Assertions are hard failures; the per-edge delta is written to {@code <out>/compare/} for the
 * owner to check on the map. Then, unless {@code -Dgravel.compare.artifacts=false}, the full pipeline
 * is run twice (legacy / V2) and {@code retained_segments.json} is diffed at SEGMENT level, plus both
 * near-miss sets.</p>
 */
class GravelAlgoCompareTest {

    private static final String DATA = "/Users/suomimar/Dropbox/dev/map-server/routing_v2/data";

    // Membership-change categories (§8.3) live in AlgoDelta, shared with the floor report.
    private static final String LOST_THROUGH_DEBLOCKED = AlgoDelta.LOST_THROUGH_DEBLOCKED;
    private static final String THROUGH_TO_ISLAND = AlgoDelta.THROUGH_TO_ISLAND;
    private static final String GAINED_ISLAND = AlgoDelta.GAINED_ISLAND;
    private static final String LOST_ISLAND_CORE = AlgoDelta.LOST_ISLAND_CORE;
    private static final String LOST_ISLAND_ACCESS = AlgoDelta.LOST_ISLAND_ACCESS;
    private static final String UNEXPLAINED = AlgoDelta.UNEXPLAINED;
    private static final String[] CATEGORIES = AlgoDelta.CATEGORIES;

    @Test
    void compareAlgorithms() throws Exception {
        DiagConfig d = DiagConfig.fromSystemProperties();
        assumeTrue(d.pbfExists(), "PBF " + d.pbf + " not present — skipping the comparison");

        File outDir = new File(DiagConfig.str("gravel.compare.out", DATA + "/gravel-compare"), "compare");
        Files.createDirectories(outDir.toPath());
        double floor = d.cfg.gridMinBlockLenM;
        double access = d.cfg.accessMinComponentCyclicRoadM;
        double tau = d.tau();

        System.out.println("\n################  ALGO COMPARE  ################");
        System.out.println(d.effectiveSettings());
        System.out.println("[settings] compare floor=" + floor + " access=" + access + " out=" + outDir);

        TrailmapGraphHopper hopper = GravelSegmentTool.buildAndImport(d.pbf, d.graph,
                d.cfg.emitNearMiss ? d.cfg.urbanDensityThreads : 0, d.cfg.urbanDensityResidentialSensitivity);
        Result r;
        try {
            BaseGraph graph = hopper.getBaseGraph();
            EncodingManager em = hopper.getEncodingManager();
            AnalysisGraph ag = GravelSegmentTool.buildAnalysisGraph(graph, em, d.cfg,
                    new GravelSegmentTool.Stats());
            if (d.cfg.enableConnectors)
                new ConnectorResolver(ag, d.cfg.connectorCostBudget).resolve();

            r = new Result();
            r.floor = floor;
            r.access = access;
            r.tau = tau;
            r.pbf = d.pbf;

            // --- Performance, measured FIRST and symmetrically (§10). Each filter runs alone from the
            // same clean baseline and its verdict is released again, so the two heap figures compare
            // like with like. Doing this after the six comparison verdicts exist would measure the
            // harness, not the filter.
            measurePerformance(ag, d, r, tau, floor, access);

            r.L = new GravelNetworkFilter(ag, tau, d.cfg.gridMinComponentCoreLenM).analyze();
            r.V = new GravelNetworkFilterV2(ag, tau, floor, access, d.cfg.v2TrunkM, d.cfg.v2OutAndBackRatio)
                    .analyze();
            r.roadFacts = AlgoDelta.roadFacts(ag, r.V);

            assertGuards(ag, r);
            classify(ag, r);
            writeOutputs(graph, ag, r, outDir);
        } finally {
            hopper.close();
        }

        if (DiagConfig.bool("gravel.compare.artifacts", true)) {
            artifactLevelRun(d, outDir, r);
            writeSummary(r, new File(outDir, "summary.json"));   // rewrite, now with the artifact diff
        }

        System.out.println("################################################################\n");
        for (String f : r.failures) System.out.println("[FAIL] " + f);
        assertTrue(r.failures.isEmpty(), "comparison guards failed:\n  " + String.join("\n  ", r.failures));
    }

    /**
     * Wall time and live heap of the filter stage alone, legacy vs V2, from the same baseline and with
     * the verdict released afterwards. Approximate by nature (the JVM decides when to collect) — it is
     * a comparison between the two filters, not an absolute footprint.
     */
    private void measurePerformance(AnalysisGraph ag, DiagConfig d, Result r, double tau, double floor,
                                    double access) {
        long baseline = usedHeapMb();

        long t0 = System.nanoTime();
        GravelNetworkFilter.Verdict tmp = new GravelNetworkFilter(ag, tau, d.cfg.gridMinComponentCoreLenM)
                .analyze();
        r.legacyMs = (System.nanoTime() - t0) / 1_000_000;
        r.legacyHeapMb = usedHeapMb() - baseline;
        tmp = null;

        baseline = usedHeapMb();
        t0 = System.nanoTime();
        GravelNetworkFilter.Verdict tmp2 = new GravelNetworkFilterV2(ag, tau, floor, access, d.cfg.v2TrunkM,
                d.cfg.v2OutAndBackRatio).analyze();
        r.v2Ms = (System.nanoTime() - t0) / 1_000_000;
        r.v2HeapMb = usedHeapMb() - baseline;
        tmp2 = null;

        System.out.printf(Locale.ROOT, "[perf] filter stage: legacy %d ms / %d MB, V2 %d ms / %d MB%n",
                r.legacyMs, r.legacyHeapMb, r.v2Ms, r.v2HeapMb);
    }

    // ------------------------------------------------------------------ guards (§8.2)

    private void assertGuards(AnalysisGraph ag, Result r) {
        int m = ag.edgeCount();

        // port5: guard 1 (refactor guard V0 == legacy(0)) and guard 3 (step-local monotonicity Vg ⊆ Vc ⊆ V)
        // were removed with the W54 step variants. Guards 2 and 4 are report lines under b5, not failures: b5 makes
        // more road grid by design (rules (a), (c)) and drops legacy island cores by design (rule 5 gridless units,
        // rule 4 out-and-back), so neither containment nor core survival is an invariant any more.

        // 2. Containment (report only).
        int gridEsc = 0, keptAEsc = 0;
        for (int e = 0; e < m; e++) {
            if (r.V.gridEdge[e] && !r.L.gridEdge[e]) gridEsc++;
            if (r.V.keptA[e] && !r.L.keptA[e]) keptAEsc++;
        }
        r.report("gridEdge(V) ⊆ gridEdge(L)", gridEsc + " edges became grid");
        r.report("keptA(V) ⊆ keptA(L)", keptAEsc + " edges became through");

        // 4. Core survival (report only): legacy case-B CORE edges V no longer keeps.
        int lostCore = 0;
        for (int e = 0; e < m; e++)
            if (legacyCoreEdge(ag, r, e) && !kept(r.V, e)) lostCore++;
        r.report("legacy keptB core ⊆ kept(V)", lostCore + " core edges dropped");
    }

    /** A legacy case-B edge that is CORE: on a gravel loop, in a cluster whose core cleared τ. */
    private static boolean legacyCoreEdge(AnalysisGraph ag, Result r, int e) {
        return AlgoDelta.legacyCoreEdge(ag, r.L, r.tau, e);
    }

    private static boolean kept(GravelNetworkFilter.Verdict v, int e) {
        return v.keptA[e] || v.keptB[e];
    }

    // ------------------------------------------------------------------ classification (§8.3)

    private void classify(AnalysisGraph ag, Result r) {
        int m = ag.edgeCount();
        V2Info info = r.V.v2;

        // Which road blocks stopped being grid? (Block ids come from V's road decomposition.)
        Set<Integer> deGridded = new TreeSet<>();
        for (int e = 0; e < m; e++)
            if (r.L.gridEdge[e] && !r.V.gridEdge[e] && info.roadBlockId[e] >= 0)
                deGridded.add(info.roadBlockId[e]);
        r.deGriddedBlocks = deGridded;

        // Attribute each changed gravel edge to the nearest de-gridded block, once, by a multi-source
        // BFS over the legacy-active graph (roads ∪ gravel ∪ admitted connectors). LOOP STRUCTURES
        // win: at a 10 km floor every road bridge that led to a sub-floor structure is a de-gridded
        // one-edge block too, and attributing a lost gravel road to "a 13 m road bridge" explains
        // nothing. The structure at the end of that chain of bridges is the answer the owner wants,
        // so cyclic blocks are the BFS sources; bridge blocks only fill in where no structure exists.
        Set<Integer> deGriddedLoops = new TreeSet<>();
        for (int e = 0; e < m; e++)
            if (info.roadBlockId[e] >= 0 && deGridded.contains(info.roadBlockId[e])
                    && r.roadFacts.blockCyclic[e])
                deGriddedLoops.add(info.roadBlockId[e]);
        r.deGriddedLoopBlocks = deGriddedLoops;
        int[] byLoop = attributeToBlocks(ag, r, deGriddedLoops);
        int[] byAny = attributeToBlocks(ag, r, deGridded);
        r.nearestDeGriddedBlock = new int[ag.nodeCount()];
        for (int v = 0; v < ag.nodeCount(); v++)
            r.nearestDeGriddedBlock[v] = byLoop[v] >= 0 ? byLoop[v] : byAny[v];

        for (int e = 0; e < m; e++) {
            String cat = AlgoDelta.categorise(ag, r.L, r.V, r.tau, e);
            if (cat == null) continue;

            Delta x = new Delta();
            x.edge = e;
            x.category = cat;
            x.labelOnly = kept(r.L, e) && kept(r.V, e);
            x.lengthM = ag.lengthM(e);
            x.wayId = ag.osmWayId(e);
            x.name = ag.name(e);
            x.ghEdgeId = ag.ghEdgeId(e);
            x.block = r.nearestDeGriddedBlock[ag.nodeA(e)];
            x.coreLenM = r.V.standaloneCoreLenByNode == null ? 0 : r.V.standaloneCoreLenByNode[ag.nodeA(e)];
            x.legacyCoreLenM = r.L.standaloneCoreLenByNode == null ? 0
                    : r.L.standaloneCoreLenByNode[ag.nodeA(e)];
            x.landingCyclicRoadM = landingRoadMetres(ag, r, e, true);
            x.landingTotalRoadM = landingRoadMetres(ag, r, e, false);
            r.deltas.add(x);
            r.count.merge(cat, 1, Integer::sum);
            r.metres.merge(cat, x.lengthM, Double::sum);
        }

        r.report(LOST_ISLAND_CORE + " empty", r.count.getOrDefault(LOST_ISLAND_CORE, 0) + " edges (b5 rules 4, 5)");
        r.note(UNEXPLAINED + " empty", r.count.getOrDefault(UNEXPLAINED, 0) == 0,
                r.count.getOrDefault(UNEXPLAINED, 0) + " edges");
    }

    /**
     * The road component a gravel edge lands on, measured in road metres on loops (or in total). Used
     * to explain LOST_ISLAND_ACCESS: the far anchor vanished because that component is a fragment.
     * Returns the largest value over the edge's endpoints' incident road edges.
     */
    private static double landingRoadMetres(AnalysisGraph ag, Result r, int e, boolean cyclic) {
        double best = 0;
        for (int v : new int[]{ag.nodeA(e), ag.nodeB(e)})
            for (int i = ag.adjBegin(v); i < ag.adjEnd(v); i++) {
                int n = ag.adjEdge(i);
                if (!r.V.road[n]) continue;
                double val = cyclic ? r.roadFacts.compCyclicLenM[n] : r.roadFacts.compTotalLenM[n];
                if (val > best) best = val;
            }
        return best;
    }

    /** Multi-source BFS: for every node, the id of the nearest de-gridded road block (-1 if none). */
    private static int[] attributeToBlocks(AnalysisGraph ag, Result r, Set<Integer> deGridded) {
        int n = ag.nodeCount(), m = ag.edgeCount();
        int[] label = new int[n];
        Arrays.fill(label, -1);
        int[] queue = new int[n];
        int head = 0, tail = 0;
        V2Info info = r.V.v2;
        for (int e = 0; e < m; e++) {
            int b = info.roadBlockId[e];
            if (b < 0 || !deGridded.contains(b)) continue;
            for (int v : new int[]{ag.nodeA(e), ag.nodeB(e)})
                if (label[v] == -1 || label[v] > b) {
                    if (label[v] == -1) queue[tail++] = v;
                    label[v] = b;
                }
        }
        while (head < tail) {
            int v = queue[head++];
            for (int i = ag.adjBegin(v); i < ag.adjEnd(v); i++) {
                int e = ag.adjEdge(i);
                if (ag.isRemoved(e)) continue;
                int w = ag.other(e, v);
                if (label[w] != -1) continue;
                label[w] = label[v];
                queue[tail++] = w;
            }
        }
        return label;
    }

    // ------------------------------------------------------------------ outputs (§8.4)

    private void writeOutputs(BaseGraph graph, AnalysisGraph ag, Result r, File outDir) throws IOException {
        // Geometry for every changed edge (tower nodes, as collectRetainedSegments does).
        for (Delta x : r.deltas) {
            PointList pts = graph.getEdgeIteratorState(x.ghEdgeId, ag.nodeB(x.edge))
                    .fetchWayGeometry(FetchMode.TOWER_ONLY);
            int last = pts.size() - 1;
            x.latA = pts.getLat(0);
            x.lonA = pts.getLon(0);
            x.latB = pts.getLat(last);
            x.lonB = pts.getLon(last);
            x.midLat = (x.latA + x.latB) / 2;
            x.midLon = (x.lonA + x.lonB) / 2;
        }
        blockFacts(ag, r);
        writeDeltaGeojsonl(r, new File(outDir, "delta_edges.geojsonl"));
        writeExamples(r, new File(outDir, "examples.md"));
        writeDeblockedBlocks(r, new File(outDir, "deblocked_blocks.csv"));
        r.analysisEdges = ag.edgeCount();
        writeSummary(r, new File(outDir, "summary.json"));
        System.out.println("[compare] wrote " + outDir);
        for (String c : CATEGORIES)
            System.out.printf(Locale.ROOT, "[compare] %-28s %7d edges %12.0f m%n", c,
                    r.count.getOrDefault(c, 0), r.metres.getOrDefault(c, 0.0));
    }

    /** Road length, edge count, attachment type and centroid of every de-gridded block. */
    private void blockFacts(AnalysisGraph ag, Result r) {
        V2Info info = r.V.v2;
        int m = ag.edgeCount();
        Map<Integer, Block> blocks = new TreeMap<>();
        for (int e = 0; e < m; e++) {
            int b = info.roadBlockId[e];
            if (b < 0 || !r.deGriddedBlocks.contains(b)) continue;
            Block blk = blocks.computeIfAbsent(b, k -> new Block(k));
            blk.edges++;
            blk.lengthM = info.roadBlockLenM[e];     // block total, identical on every member edge
            blk.sampleWayId = blk.sampleWayId == 0 ? ag.osmWayId(e) : blk.sampleWayId;
            blk.nodes.add(ag.nodeA(e));
            blk.nodes.add(ag.nodeB(e));
            blk.sampleEdge = e;
        }
        // Attachment: vertices of the block that also carry a road edge of another block.
        for (Block blk : blocks.values()) {
            for (int v : blk.nodes) {
                boolean external = false, qualifying = false;
                for (int i = ag.adjBegin(v); i < ag.adjEnd(v); i++) {
                    int e = ag.adjEdge(i);
                    if (!r.V.road[e] || info.roadBlockId[e] == blk.id) continue;
                    external = true;
                    if (info.roadBlockQualifies[e]) qualifying = true;
                }
                if (external) {
                    blk.attachments++;
                    blk.touchesQualifying |= qualifying;
                }
            }
            blk.attachment = blk.attachments == 0 ? "isolated"
                    : blk.attachments == 1 ? (blk.touchesQualifying ? "single junction" : "stub")
                    : "between";
            blk.fragile = blk.lengthM >= 0.8 * r.floor;
        }
        for (Delta x : r.deltas) {
            Block blk = blocks.get(x.block);
            if (blk == null) continue;
            if (LOST_THROUGH_DEBLOCKED.equals(x.category)) blk.lostGravelM += x.lengthM;
            else if (THROUGH_TO_ISLAND.equals(x.category)) blk.relabelledGravelM += x.lengthM;
            if (blk.centroidN == 0) {
                blk.centroidLat = x.midLat;
                blk.centroidLon = x.midLon;
                blk.centroidN = 1;
            }
        }
        r.blocks = blocks;
    }

    private void writeDeltaGeojsonl(Result r, File f) throws IOException {
        ObjectMapper om = new ObjectMapper();
        try (PrintWriter w = new PrintWriter(f, StandardCharsets.UTF_8)) {
            for (Delta x : r.deltas) {
                ObjectNode feat = om.createObjectNode();
                feat.put("type", "Feature");
                ObjectNode geom = feat.putObject("geometry");
                geom.put("type", "LineString");
                ArrayNode cs = geom.putArray("coordinates");
                cs.addArray().add(round7(x.lonA)).add(round7(x.latA));
                cs.addArray().add(round7(x.lonB)).add(round7(x.latB));
                ObjectNode p = feat.putObject("properties");
                p.put("osm_way_id", x.wayId);
                p.put("name", x.name == null ? "" : x.name);
                p.put("gh_edge_id", x.ghEdgeId);
                p.put("category", x.category);
                p.put("label_only", x.labelOnly);
                p.put("length_m", Math.round(x.lengthM));
                p.put("mid_lat", round7(x.midLat));
                p.put("mid_lon", round7(x.midLon));
                p.put("block_id", x.block);
                Block blk = r.blocks.get(x.block);
                p.put("block_road_len_m", blk == null ? 0 : Math.round(blk.lengthM));
                p.put("block_edges", blk == null ? 0 : blk.edges);
                p.put("block_attachment", blk == null ? "" : blk.attachment);
                p.put("core_len_m", Math.round(x.coreLenM));
                p.put("legacy_core_len_m", Math.round(x.legacyCoreLenM));
                p.put("tau_m", Math.round(r.tau));
                p.put("landing_cyclic_road_m", Math.round(x.landingCyclicRoadM));
                p.put("landing_total_road_m", Math.round(x.landingTotalRoadM));
                p.put("access_threshold_m", Math.round(r.access));
                w.println(om.writeValueAsString(feat));
            }
        }
    }

    private void writeExamples(Result r, File f) throws IOException {
        try (PrintWriter w = new PrintWriter(f, StandardCharsets.UTF_8)) {
            w.println("# Legacy → V2: what changed, with examples on the map");
            w.println();
            w.printf(Locale.ROOT, "Extract `%s`, block floor **%.0f m**, access threshold **%.0f m**, "
                    + "τ **%.0f m**.%n%n", r.pbf, r.floor, r.access, r.tau);
            w.println("Lost gravel is attributed to the nearest de-gridded **loop structure** along the "
                    + "graph — a road block of two or more edges. Single road bridges that also stopped "
                    + "being grid are used only as a fallback where no structure is reachable, because "
                    + "\"anchored only by a 13 m road bridge\" explains nothing: the structure at the end "
                    + "of that chain of bridges is the reason. Each edge is attributed exactly once, so "
                    + "no metre is counted twice.");
            w.println();
            w.println("| category | edges | metres |");
            w.println("|---|---:|---:|");
            for (String c : CATEGORIES)
                w.printf(Locale.ROOT, "| %s | %d | %.0f |%n", c, r.count.getOrDefault(c, 0),
                        r.metres.getOrDefault(c, 0.0));
            w.println();
            for (String c : CATEGORIES) {
                List<Delta> ex = examplesFor(r, c);
                if (ex.isEmpty()) continue;
                w.println("## " + c + " (" + r.count.getOrDefault(c, 0) + " edges, showing "
                        + ex.size() + ")");
                w.println();
                for (Delta x : ex) {
                    w.printf(Locale.ROOT, "- [way %d](https://www.openstreetmap.org/way/%d) %s — %.0f m "
                                    + "at `%.5f,%.5f`%n", x.wayId, x.wayId,
                            x.name == null || x.name.isEmpty() ? "(unnamed)" : "**" + x.name + "**",
                            x.lengthM, x.midLat, x.midLon);
                    w.println("  " + reason(r, x));
                }
                w.println();
            }
        }
    }

    /** Largest first, at most one per way and one per 0.25° cell, topped up if that yields too few. */
    private List<Delta> examplesFor(Result r, String category) {
        List<Delta> all = new ArrayList<>();
        for (Delta x : r.deltas) if (x.category.equals(category)) all.add(x);
        all.sort((a, b) -> Double.compare(b.lengthM, a.lengthM));
        int want = Math.min(15, all.size());
        List<Delta> out = new ArrayList<>();
        Set<Integer> ways = new HashSet<>();
        Set<String> cells = new HashSet<>();
        Set<String> names = new HashSet<>();
        for (Delta x : all) {
            if (out.size() >= want) break;
            String cell = (int) (x.midLat * 4) + "/" + (int) (x.midLon * 4);
            String name = x.name == null ? "" : x.name;
            if (!ways.add(x.wayId) || !cells.add(cell)) continue;
            if (!name.isEmpty() && !names.add(name)) continue;
            out.add(x);
        }
        for (Delta x : all) {                       // top up if the spread rule was too strict
            if (out.size() >= want) break;
            if (!out.contains(x)) out.add(x);
        }
        return out;
    }

    /** The plain-words reason the owner reads. If this is not enough to see it on the map, fix it. */
    private String reason(Result r, Delta x) {
        Block b = r.blocks.get(x.block);
        String blockPhrase;
        if (b == null)
            blockPhrase = "the road that anchored it is no longer grid";
        else if (b.edges == 1)
            blockPhrase = String.format(Locale.ROOT, "anchored only by a %.0f m road bridge that now "
                    + "leads to no real network (no road loop structure anywhere near it clears the "
                    + "%.0f m floor)", b.lengthM, r.floor);
        else
            blockPhrase = String.format(Locale.ROOT, "anchored only by a %.0f m road loop structure "
                            + "(%d road edges, attached %s), below the %.0f m floor",
                    b.lengthM, b.edges, b.attachment, r.floor);
        switch (x.category) {
            case LOST_THROUGH_DEBLOCKED:
                return String.format(Locale.ROOT, "%s; gravel on loops %.0f m < τ %.0f m → dropped.",
                        blockPhrase, x.coreLenM, r.tau);
            case THROUGH_TO_ISLAND:
                return String.format(Locale.ROOT, "%s; but gravel on loops %.0f m ≥ τ %.0f m → still "
                        + "emitted, relabelled through → island.", blockPhrase, x.coreLenM, r.tau);
            case GAINED_ISLAND:
                return String.format(Locale.ROOT, "not kept by legacy (legacy cluster %.0f m on loops), now an "
                                + "island under V2; it lands on a road component with %.0f m of road on loops.",
                        x.legacyCoreLenM, x.landingCyclicRoadM);
            case AlgoDelta.GAINED_THROUGH:
                return String.format(Locale.ROOT, "%s by legacy, now through under V2 (b5 grid: rules (a), (c)).",
                        r.L.keptB[x.edge] ? "island" : "not kept");
            case LOST_ISLAND_ACCESS:
                return String.format(Locale.ROOT, "legacy access stick: its far anchor is gone. The road "
                                + "it lands on has %.0f m of road on loops (total road %.0f m), below the "
                                + "%.0f m access threshold → a fragment, not an exit.",
                        x.landingCyclicRoadM, x.landingTotalRoadM, r.access);
            case LOST_ISLAND_CORE:
                return String.format(Locale.ROOT, "a legacy island core edge was dropped (core %.0f m vs τ %.0f m): "
                        + "b5 rule 5 (unit without grid) or rule 4 (out-and-back); why_way.sh names which.",
                        x.legacyCoreLenM, r.tau);
            default:
                return "UNEXPLAINED: this membership change fits no category — investigate with "
                        + "why_way.sh before reading any other number.";
        }
    }

    private void writeDeblockedBlocks(Result r, File f) throws IOException {
        try (PrintWriter w = new PrintWriter(f, StandardCharsets.UTF_8)) {
            w.println("block_id,is_loop_structure,road_len_m,edges,attachment,fragile,lost_gravel_m,"
                    + "relabelled_gravel_m,sample_way_id,centroid_lat,centroid_lon,osm_link");
            List<Block> bs = new ArrayList<>(r.blocks.values());
            bs.sort((a, b) -> Double.compare(b.lostGravelM + b.relabelledGravelM,
                    a.lostGravelM + a.relabelledGravelM));
            for (Block b : bs)
                w.printf(Locale.ROOT, "%d,%b,%.0f,%d,%s,%b,%.0f,%.0f,%d,%.5f,%.5f,"
                                + "https://www.openstreetmap.org/way/%d%n",
                        b.id, b.edges > 1, b.lengthM, b.edges, b.attachment, b.fragile, b.lostGravelM,
                        b.relabelledGravelM, b.sampleWayId, b.centroidLat, b.centroidLon, b.sampleWayId);
        }
    }

    /**
     * Live heap right after a filter run, with a hint to collect first. Approximate by nature (the JVM
     * decides when to collect), which is why it is reported as a figure to compare, not a hard limit.
     */
    private static long usedHeapMb() {
        System.gc();
        Runtime rt = Runtime.getRuntime();
        return (rt.totalMemory() - rt.freeMemory()) / (1024 * 1024);
    }

    private void writeSummary(Result r, File f) throws IOException {
        ObjectMapper om = new ObjectMapper();
        ObjectNode root = om.createObjectNode();
        ObjectNode cfg = root.putObject("config");
        cfg.put("pbf", r.pbf);
        cfg.put("tau_m", r.tau);
        cfg.put("grid_min_block_len_m", r.floor);
        cfg.put("access_min_component_cyclic_road_m", r.access);
        cfg.put("legacy_grid_min_component_core_len_m", 3000);
        ObjectNode guards = root.putObject("guards");
        for (Map.Entry<String, String> e : r.guardResults.entrySet()) guards.put(e.getKey(), e.getValue());
        ArrayNode skipped = root.putArray("guards_skipped");
        for (String s : r.skipped) skipped.add(s);
        ObjectNode cats = root.putObject("categories");
        for (String c : CATEGORIES) {
            ObjectNode n = cats.putObject(c);
            n.put("edges", r.count.getOrDefault(c, 0));
            n.put("metres", Math.round(r.metres.getOrDefault(c, 0.0)));
        }
        ObjectNode tot = root.putObject("totals");
        tot.put("analysis_edges", r.analysisEdges);
        tot.put("gravel_edges", countTrue(r.L.gravel));
        tot.put("grid_edges_legacy", countTrue(r.L.gridEdge));
        tot.put("grid_edges_v2", countTrue(r.V.gridEdge));
        tot.put("keptA_legacy", countTrue(r.L.keptA));
        tot.put("keptA_v2", countTrue(r.V.keptA));
        tot.put("keptB_legacy", countTrue(r.L.keptB));
        tot.put("keptB_v2", countTrue(r.V.keptB));
        tot.put("degridded_blocks", r.deGriddedBlocks.size());
        tot.put("degridded_loop_structures", r.deGriddedLoopBlocks.size());
        ObjectNode perf = root.putObject("filter_stage_ms");
        perf.put("legacy", r.legacyMs);
        perf.put("v2", r.v2Ms);
        ObjectNode heap = root.putObject("used_heap_mb_after_filter");
        heap.put("legacy", r.legacyHeapMb);
        heap.put("v2", r.v2HeapMb);
        heap.put("note", "live heap growth of ONE filter run measured alone from a clean baseline "
                + "(System.gc() hint before and after, verdict released between the two runs). "
                + "Approximate — a legacy-vs-V2 comparison, not an absolute footprint.");
        if (r.artifacts != null) root.set("artifact_level", r.artifacts);
        om.writerWithDefaultPrettyPrinter().writeValue(f, root);
    }

    private static int countTrue(boolean[] a) {
        int n = 0;
        for (boolean b : a) if (b) n++;
        return n;
    }

    private static double round7(double v) {
        return Math.round(v * 1e7) / 1e7;
    }

    // ------------------------------------------------------------------ artifact-level run (§8.2)

    /** Run the whole pipeline twice into fresh out dirs and diff the artifacts at SEGMENT level. */
    private void artifactLevelRun(DiagConfig d, File outDir, Result r) throws Exception {
        File legacyOut = new File(outDir, "artifacts-legacy");
        File v2Out = new File(outDir, "artifacts-v2");
        Files.createDirectories(legacyOut.toPath());
        Files.createDirectories(v2Out.toPath());

        GravelAnalysisConfig lc = DiagConfig.fromSystemProperties().cfg;
        lc.filterAlgorithm = GravelAnalysisConfig.FilterAlgorithm.LEGACY;
        GravelSegmentTool.run(lc, d.pbf, d.graph, legacyOut);

        GravelAnalysisConfig vc = DiagConfig.fromSystemProperties().cfg;
        vc.filterAlgorithm = GravelAnalysisConfig.FilterAlgorithm.V2;
        GravelSegmentTool.run(vc, d.pbf, d.graph, v2Out);

        ObjectMapper om = new ObjectMapper();
        ObjectNode arts = om.createObjectNode();
        for (String pass : new String[]{"", "near_miss_", "near_miss_connector_"}) {
            File a = new File(legacyOut, pass + "retained_segments.json");
            File b = new File(v2Out, pass + "retained_segments.json");
            if (!a.exists() || !b.exists()) continue;
            ObjectNode n = arts.putObject(pass.isEmpty() ? "baseline" : pass.replaceAll("_$", ""));
            diffSegments(om, a, b, n);
        }
        r.artifacts = arts;
        System.out.println("[compare] artifact-level diff: " + arts.toPrettyString());
    }

    /**
     * Segment-level diff of two {@code retained_segments.json} files: equal way sets can still hide
     * lost PARTS of ways, so segments (way id + the four rounded coordinates) are the unit.
     */
    private void diffSegments(ObjectMapper om, File legacy, File v2, ObjectNode into) throws IOException {
        Map<String, Integer> a = readSegments(om, legacy);
        Map<String, Integer> b = readSegments(om, v2);
        Set<String> onlyA = new TreeSet<>(a.keySet());
        onlyA.removeAll(b.keySet());
        Set<String> onlyB = new TreeSet<>(b.keySet());
        onlyB.removeAll(a.keySet());
        into.put("segments_legacy", a.size());
        into.put("segments_v2", b.size());
        into.put("segments_only_legacy", onlyA.size());
        into.put("segments_only_v2", onlyB.size());
        Set<Integer> waysA = new TreeSet<>(a.values());
        Set<Integer> waysB = new TreeSet<>(b.values());
        Set<Integer> lostWays = new TreeSet<>(waysA);
        lostWays.removeAll(waysB);
        Set<Integer> gainedWays = new TreeSet<>(waysB);
        gainedWays.removeAll(waysA);
        into.put("ways_legacy", waysA.size());
        into.put("ways_v2", waysB.size());
        into.put("ways_only_legacy", lostWays.size());
        into.put("ways_only_v2", gainedWays.size());
    }

    /** segment key ("wayId|lat,lon,lat,lon") → way id. */
    private Map<String, Integer> readSegments(ObjectMapper om, File f) throws IOException {
        Map<String, Integer> out = new HashMap<>();
        com.fasterxml.jackson.databind.JsonNode root = om.readTree(f);
        // retained_segments.json is {"ways": {"<wayId>": [[latA,lonA,latB,lonB], …]}}
        com.fasterxml.jackson.databind.JsonNode segs = root.has("ways") ? root.get("ways") : root;
        java.util.Iterator<String> it = segs.fieldNames();
        while (it.hasNext()) {
            String wid = it.next();
            for (com.fasterxml.jackson.databind.JsonNode seg : segs.get(wid))
                out.put(wid + "|" + seg.toString(), Integer.parseInt(wid));
        }
        return out;
    }

    // ------------------------------------------------------------------ data holders

    private static final class Result {
        GravelNetworkFilter.Verdict L, V;
        AlgoDelta.RoadFacts roadFacts;
        double floor, access, tau;
        String pbf;
        long legacyMs, v2Ms, legacyHeapMb, v2HeapMb;
        int analysisEdges;
        final List<Delta> deltas = new ArrayList<>();
        final Map<String, Integer> count = new LinkedHashMap<>();
        final Map<String, Double> metres = new LinkedHashMap<>();
        final Map<String, String> guardResults = new LinkedHashMap<>();
        final List<String> failures = new ArrayList<>();
        final List<String> skipped = new ArrayList<>();
        Set<Integer> deGriddedBlocks = new TreeSet<>();
        Set<Integer> deGriddedLoopBlocks = new TreeSet<>();
        int[] nearestDeGriddedBlock;
        Map<Integer, Block> blocks = new TreeMap<>();
        ObjectNode artifacts;

        void note(String guard, boolean ok, String detail) {
            guardResults.put(guard, ok ? "PASS" : "FAIL — " + detail);
            System.out.println("[guard] " + (ok ? "PASS  " : "FAIL  ") + guard
                    + (ok ? "" : " — " + detail));
            if (!ok) failures.add(guard + " — " + detail);
        }

        /** A former guard that b5 breaks by design: printed and written to the summary, never a failure. */
        void report(String guard, String detail) {
            guardResults.put(guard, "REPORT — " + detail);
            System.out.println("[guard] REPORT " + guard + " — " + detail);
        }
    }

    private static final class Delta {
        int edge, ghEdgeId, wayId, block;
        String category, name;
        boolean labelOnly;
        double lengthM, coreLenM, legacyCoreLenM, landingCyclicRoadM, landingTotalRoadM;
        double latA, lonA, latB, lonB, midLat, midLon;
    }

    private static final class Block {
        final int id;
        final Set<Integer> nodes = new HashSet<>();
        int edges, attachments, sampleWayId, sampleEdge, centroidN;
        double lengthM, lostGravelM, relabelledGravelM, centroidLat, centroidLon;
        boolean touchesQualifying, fragile;
        String attachment = "";

        Block(int id) {
            this.id = id;
        }
    }
}
