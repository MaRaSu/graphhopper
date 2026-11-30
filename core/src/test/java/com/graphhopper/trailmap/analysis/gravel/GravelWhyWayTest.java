package com.graphhopper.trailmap.analysis.gravel;

import com.graphhopper.routing.ev.BooleanEncodedValue;
import com.graphhopper.routing.ev.EnumEncodedValue;
import com.graphhopper.routing.ev.IntEncodedValue;
import com.graphhopper.routing.ev.RoadClass;
import com.graphhopper.routing.ev.VehicleAccess;
import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.storage.NodeAccess;
import com.graphhopper.trailmap.TrailmapGraphHopper;
import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.prune.ConnectorResolver;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilter;
import com.graphhopper.trailmap.analysis.gravel.prune.NetworkFilters;
import com.graphhopper.trailmap.analysis.gravel.prune.V2Info;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRole;
import com.graphhopper.trailmap.shared.GravelScale;
import com.graphhopper.trailmap.shared.PredictedSurface;
import com.graphhopper.util.EdgeExplorer;
import com.graphhopper.util.EdgeIterator;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.TreeSet;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * PRODUCTISED DIAGNOSTIC — "why is way X kept or dropped by the gravel extraction?"
 *
 * <p>Run it: {@code bash gravel-viz/why_way.sh <wayId> [moreIds...]} (or directly with
 * {@code -Dgravel.diag.ways=26216742,26216737}). For each way it prints ONE grounded verdict:
 * the authoritative keptA/keptB, how many independent routes it has to the road grid (Test 1) and where
 * they are cut if there are fewer than two, the standalone looped core vs τ (Test 2), and the bottom-line
 * reason. The reasons come from {@link WhyWayReasons}, which counts per EDGE and checks every count against
 * the verdict: a "TOOL MISMATCH" line means the tool is wrong, not the filter.</p>
 *
 * <p>This is the reliable diagnostic referenced by the CLAUDE.md "gravel diagnostic protocol".
 * Do NOT reason from any other derived metric (e.g. a TARGET-only "grid junctions" count) — those
 * are misleading. The {@code /route} endpoint at localhost:8989 is ground truth for real
 * connectivity; the user's observation outranks this tool if they disagree.</p>
 */
class GravelWhyWayTest {

    private BaseGraph graph;
    private AnalysisGraph ag;
    private GravelNetworkFilter.Verdict vd;
    private WhyWayReasons reasons;
    private WhyWayReasons.Reality reality;
    private double tau;
    /** V2 input: analysis edges closed by the permit rule (GravelSegmentTool.closePermit). */
    private boolean[] permitClosed;

    @Test
    void explainWays() {
        DiagConfig diag = DiagConfig.fromSystemProperties();
        System.out.println(diag.effectiveSettings());
        assumeTrue(diag.pbfExists(), "PBF " + diag.pbf + " not present — skipping");
        long[] ways = parseWays(System.getProperty("gravel.diag.ways", "26216742,26216737"));

        GravelAnalysisConfig cfg = diag.cfg;
        final double THRESHOLD = cfg.gravelSizeThresholdM;

        TrailmapGraphHopper hopper = GravelSegmentTool.buildAndImport(diag.pbf, diag.graph,
                cfg.emitNearMiss ? cfg.urbanDensityThreads : 0, cfg.urbanDensityResidentialSensitivity,
                cfg.mtkFile);
        try {
            graph = hopper.getBaseGraph();
            EncodingManager em = hopper.getEncodingManager();
            System.out.println("[settings] graph carries MTK values: " + GravelSegmentTool.hasOsmCopies(em));
            // the production input, as GravelSegmentTool.filteredBaselineGraph builds it (V2: permit closed first)
            ag = GravelSegmentTool.buildAnalysisGraph(graph, em, cfg, new GravelSegmentTool.Stats());
            boolean[] removed0 = new boolean[ag.edgeCount()];
            for (int e = 0; e < ag.edgeCount(); e++) removed0[e] = ag.isRemoved(e);
            GravelSegmentTool.closePermit(graph, em, cfg, ag);
            permitClosed = new boolean[ag.edgeCount()];
            for (int e = 0; e < ag.edgeCount(); e++) permitClosed[e] = ag.isRemoved(e) && !removed0[e];
            if (cfg.enableConnectors) new ConnectorResolver(ag, cfg.connectorCostBudget).resolve();
            tau = diag.tau();
            vd = NetworkFilters.create(cfg, ag, tau).analyze();
            reasons = new WhyWayReasons(ag, vd, tau, new boolean[ag.edgeCount()], cfg.connectorCostBudget);
            reality = bikeGraph(em);

            EnumEncodedValue<GravelScale> gsEnc = em.getEnumEncodedValue(GravelScale.KEY, GravelScale.class);
            EnumEncodedValue<RoadClass> rcEnc = em.getEnumEncodedValue(RoadClass.KEY, RoadClass.class);
            EnumEncodedValue<PredictedSurface> psEnc = em.getEnumEncodedValue(PredictedSurface.KEY, PredictedSurface.class);

            System.out.println("\n################  WHY-WAY DIAGNOSTIC (" + cfg.filterAlgorithm
                    + ", τ=" + (int) THRESHOLD + "m)  ################");
            for (long w : ways) explain(gsEnc, rcEnc, psEnc, w);
            System.out.println("################################################################\n");
        } finally {
            hopper.close();
        }
    }

    /** The base graph's edges a bicycle may use in either direction. */
    private WhyWayReasons.Reality bikeGraph(EncodingManager em) {
        String bikeKey = VehicleAccess.key("bike");
        BooleanEncodedValue bikeEnc = em.hasEncodedValue(bikeKey) ? em.getBooleanEncodedValue(bikeKey) : null;
        IntEncodedValue widEnc = em.getIntEncodedValue("osm_way_id");
        EdgeExplorer explorer = graph.createEdgeExplorer();
        return new WhyWayReasons.Reality() {
            @Override
            public void edges(int node, WhyWayReasons.EdgeSink sink) {
                EdgeIterator it = explorer.setBaseNode(node);
                while (it.next())
                    if (bikeEnc == null || it.get(bikeEnc) || it.getReverse(bikeEnc))
                        sink.edge(it.getEdge(), it.getAdjNode(), it.getDistance());
            }

            @Override
            public long wayId(int ghEdge) {
                return graph.getEdgeIteratorState(ghEdge, Integer.MIN_VALUE).get(widEnc) & 0xFFFFFFFFL;
            }
        };
    }

    private void explain(EnumEncodedValue<GravelScale> gsEnc, EnumEncodedValue<RoadClass> rcEnc,
                         EnumEncodedValue<PredictedSurface> psEnc, long wayId) {
        Set<Integer> src = new HashSet<>();
        List<Integer> edges = new ArrayList<>();
        int kA = 0, kB = 0; double len = 0; String name = "", rc = "", surf = "";
        for (int e = 0; e < ag.edgeCount(); e++) {
            if (way(e) != wayId || ag.role(e) != EdgeRole.TARGET) continue;
            src.add(ag.nodeA(e)); src.add(ag.nodeB(e));
            edges.add(e); len += ag.lengthM(e); if (vd.keptA[e]) kA++; if (vd.keptB[e]) kB++;
            if (name.isEmpty() && ag.name(e) != null) name = ag.name(e);
            rc = graph.getEdgeIteratorState(ag.ghEdgeId(e), ag.nodeB(e)).get(rcEnc).toString();
            surf = graph.getEdgeIteratorState(ag.ghEdgeId(e), ag.nodeB(e)).get(psEnc).toString();
        }
        int tEdges = edges.size();
        System.out.println("\n=== way " + wayId + " '" + name + "' ===");
        if (tEdges == 0) {
            // Not a TARGET way — say why (role at classification).
            for (int e = 0; e < ag.edgeCount(); e++)
                if (way(e) == wayId) {
                    System.out.println("  NOT TARGET: classified " + ag.role(e) + " (road_class="
                            + graph.getEdgeIteratorState(ag.ghEdgeId(e), ag.nodeB(e)).get(rcEnc)
                            + ", gravel_scale=" + graph.getEdgeIteratorState(ag.ghEdgeId(e), ag.nodeB(e)).get(gsEnc) + ")");
                    return;
                }
            System.out.println("  not present in the analysis graph (IGNORED at classification, or absent in PBF)");
            return;
        }
        boolean kept = kA > 0 || kB > 0;
        System.out.printf("  %d TARGET edges (%.0fm), road_class=%s, surface=%s%n", tEdges, len, rc, surf);
        System.out.printf("  VERDICT: %s   (keptA=%d/%d via Test 1, keptB=%d/%d via %s)%n",
                kept ? "KEPT" : "DROPPED", kA, tEdges, kB, tEdges,
                vd.v2 != null ? "destinations and their links (V2)" : "Test 2");

        int routes = explainTest1(edges, wayId);
        if (vd.v2 != null) {
            // V2 (b5): destinations, access, out-and-back, exits, from the filter's own diagnostics
            explainV2(src, edges, kA, kB, routes);
            return;
        }
        List<Integer> standalone = new ArrayList<>();
        for (int e : edges) if (reasons.r2[e]) standalone.add(e);
        List<Set<Integer>> clusters = reasons.clusters(standalone);
        Map<WhyWayReasons.Test2, List<Integer>> test2 = explainTest2(standalone, clusters);
        bottomLine(edges, kA, kB, routes, test2);
    }

    private long way(int e) {
        return ag.osmWayId(e) & 0xFFFFFFFFL;
    }

    private String at(int node) {
        NodeAccess na = graph.getNodeAccess();
        return String.format("%d (%.6f,%.6f)", node, na.getLat(node), na.getLon(node));
    }

    /**
     * Test 1 per edge: two routes, one leaving each end, to two distinct grid junctions. Prints the way's best edge
     * (the count per edge when they differ) and returns its count.
     */
    private int explainTest1(List<Integer> edges, long wayId) {
        DisjointRoutes best = null, bestReal = null;
        int bestEdge = -1, mismatches = 0;
        int[] n = new int[3];
        double[] metres = new double[3];
        for (int e : edges) {
            DisjointRoutes r = reasons.test1(e), real = reasons.real(e, reality);
            if (!reasons.test1Agrees(e, r)) mismatches++;
            n[r.count]++;
            metres[r.count] += ag.lengthM(e);
            boolean better = best == null || r.count > best.count || (r.count == best.count
                    && (real.count > bestReal.count || (real.count == bestReal.count
                    && ag.lengthM(e) > ag.lengthM(bestEdge))));
            if (better) { best = r; bestReal = real; bestEdge = e; }
        }
        System.out.printf("  Test 1 (two routes, one from each end, to two distinct grid junctions): "
                + "analysis=%d route(s), reality(bike)=%d route(s)%n", best.count, bestReal.count);
        if (edges.size() > 1)
            System.out.printf("    per edge: 2 routes %d edges (%.0fm), 1 route %d (%.0fm), none %d (%.0fm)%s%n",
                    n[2], metres[2], n[1], metres[1], n[0], metres[0],
                    best.count < 2 ? String.format("; below: its edge of %.0fm", ag.lengthM(bestEdge)) : "");
        if (mismatches > 0)
            System.out.printf("    TOOL MISMATCH: the route count disagrees with keptA on %d edge(s); trust keptA%n", mismatches);
        if (best.count == 2) {
            // the routes found for the way's best edge: where they end and which admitted connectors they ride
            for (List<DisjointRoutes.Step> route : best.routes) {
                Set<Long> conn = new java.util.LinkedHashSet<>();
                double m = 0;
                for (DisjointRoutes.Step s : route) {
                    m += ag.lengthM(s.edge);
                    if (ag.role(s.edge) == EdgeRole.CONNECTOR) conn.add(way(s.edge));
                }
                int end = route.isEmpty() ? -1 : route.get(route.size() - 1).to;
                System.out.printf("    route of %.0fm to grid node %s%s%n", m, end < 0 ? "(the edge's own end)" : at(end),
                        conn.isEmpty() ? "" : ", over admitted connectors of way(s) " + conn);
            }
        }
        if (best.count == 1) {
            int cutEdge = reasons.cutEdge(bestEdge, best);
            System.out.printf("    grid attachment at node %s  | %s%n", at(best.firstTarget), cutEdge >= 0
                    ? "single route gated by cut-edge way " + way(cutEdge)
                    + (way(cutEdge) == wayId ? " (this way's own edge)" : "")
                    : "no single cut edge");
            System.out.println("    -> " + cutText(best) + ".");
        } else if (best.count == 0) {
            System.out.println("    no route to the grid over backbone roads, gravel and admitted connectors");
        }
        if (best.count < 2) {
            if (bestReal.count > best.count) {
                System.out.printf("    -> reality has %d route(s) but analysis has %d. Least use of ways the analysis "
                        + "does not ride, %.0fm in all:%n", bestReal.count, best.count, bestReal.cost);
                for (String s : reasons.outsideAnalysis(bestReal, reality)) System.out.println("         " + s);
            } else {
                System.out.printf("    -> the bike graph has no further route either (%d).%n", bestReal.count);
            }
        }
        return best.count;
    }

    private String cutText(DisjointRoutes r) {
        switch (r.cut) {
            case DEAD_END:
                return "a dead end: every route leaves through node " + at(r.cutNode)
                        + "; its other end reaches no grid junction";
            case JUNCTION:
                return "every route passes junction node " + at(r.cutNode);
            case EDGE:
                return "every route passes an edge of way " + way(r.cutEdge) + " at node " + at(ag.nodeA(r.cutEdge));
            case ONE_TARGET:
                return "every route ends at the same grid junction, node " + at(r.cutNode);
            default:
                throw new IllegalStateException(r.cut + " with " + r.count + " route(s)");
        }
    }

    /** Test 2: the looped core of the way's standalone cluster(s), and why each standalone edge is kept or not. */
    private Map<WhyWayReasons.Test2, List<Integer>> explainTest2(List<Integer> standalone, List<Set<Integer>> clusters) {
        Map<WhyWayReasons.Test2, List<Integer>> out = new EnumMap<>(WhyWayReasons.Test2.class);
        if (standalone.isEmpty()) {
            System.out.println("  Test 2 (standalone looped core ≥ τ): not evaluated, every edge is kept by Test 1");
            return out;
        }
        String how = "";   // legacy only
        for (Set<Integer> c : clusters)
            System.out.printf("  Test 2 (standalone looped core ≥ τ): core=%.0fm  τ=%.0fm%s%n",
                    reasons.coreLen(ag.nodeA(c.iterator().next())), tau, how);
        int mismatches = 0;
        for (int e : standalone) {
            DisjointRoutes r = reasons.test2(e);
            if (!reasons.test2Agrees(e, r)) mismatches++;
            out.computeIfAbsent(reasons.test2Reason(e, r), k -> new ArrayList<>()).add(e);
        }
        if (mismatches > 0)
            System.out.printf("    TOOL MISMATCH: the access count disagrees with keptB on %d edge(s); trust keptB%n", mismatches);
        return out;
    }

    private void bottomLine(List<Integer> edges, int kA, int kB, int routes, Map<WhyWayReasons.Test2, List<Integer>> test2) {
        int tEdges = edges.size(), dropped = tEdges - kA - kB, onCore = 0;
        for (int e : edges) if (vd.keptB[e] && vd.standaloneCore[e]) onCore++;
        String byCore = String.format("on a qualifying looped core %d, on its access %d", onCore, kB - onCore);
        if (kA > 0 || kB > 0) {
            List<String> parts = new ArrayList<>();
            if (kA > 0) parts.add("by Test 1 (through-route to the grid)" + count(kA, tEdges));
            if (kB > 0) parts.add("by Test 2 (standalone loop ≥ τ: " + byCore + ")" + count(kB, tEdges));
            System.out.println("  >>> KEPT " + String.join(" and ", parts) + ".");
            if (dropped > 0) System.out.println("      " + dropped + "/" + tEdges + " edges DROPPED — " + dropReasons(test2, dropped));
            return;
        }
        System.out.println("  >>> DROPPED — " + (routes == 0 ? "no route" : "only " + routes + " independent route")
                + " to the grid (Test 1 needs 2); " + dropReasons(test2, dropped));
        System.out.println("      To qualify: a 2nd independent route to another grid junction (Test 1), or " + toQualify(test2) + " (Test 2).");
    }

    private static String count(int n, int of) {
        return n == of ? "" : ": " + n + "/" + of + " edges";
    }

    /** The true reason per group of dropped edges; counts only when the edges differ. */
    private String dropReasons(Map<WhyWayReasons.Test2, List<Integer>> test2, int dropped) {
        List<String> parts = new ArrayList<>();
        for (Map.Entry<WhyWayReasons.Test2, List<Integer>> g : test2.entrySet()) {
            if (g.getKey() == WhyWayReasons.Test2.KEPT) continue;
            Set<String> cores = new TreeSet<>();
            for (int e : g.getValue()) cores.add(String.format("%.0fm", reasons.coreLen(ag.nodeA(e))));
            String core = String.join(", ", cores);
            String text;
            switch (g.getKey()) {
                case TAIL_PRUNED:
                    text = "a dead end of a qualifying cluster (core " + core
                            + "): judged as an island, its own loops are < τ (V2 tail prune, goal §8)";
                    break;
                case CORE_BELOW_TAU:
                    text = "its standalone cluster's looped core " + core + " < τ " + String.format("%.0fm", tau) + " (Test 2)";
                    break;
                case DEAD_END:
                    text = "a dead end of a qualifying cluster (core " + core + " ≥ τ): only one way from it, over "
                            + "standalone gravel, to a qualifying core, the kept network or an admitted exit (Test 2 needs 2)";
                    break;
                case NO_ANCHOR:
                    text = "its cluster's looped core " + core + " ≥ τ is reached only over admitted connectors: "
                            + "its own standalone gravel touches no qualifying core, kept network or admitted exit (Test 2)";
                    break;
                default:
                    text = "TOOL MISMATCH: two ways to Test 2 anchors, yet not kept; no reason found";
            }
            parts.add((g.getValue().size() < dropped ? g.getValue().size() + " edges: " : "") + text);
        }
        if (Double.isInfinite(tau)) return "Test 2 is off.";
        return String.join("; ", parts) + ".";
    }

    private String toQualify(Map<WhyWayReasons.Test2, List<Integer>> test2) {
        List<String> parts = new ArrayList<>();
        if (test2.containsKey(WhyWayReasons.Test2.CORE_BELOW_TAU))
            parts.add("a looped core ≥ τ in its cluster, with the way on it or on its access");
        if (test2.containsKey(WhyWayReasons.Test2.DEAD_END) || test2.containsKey(WhyWayReasons.Test2.TAIL_PRUNED))
            parts.add("loops ≥ τ on the dead-end side, or a 2nd way from there to a qualifying core, the kept network or an admitted exit");
        if (test2.containsKey(WhyWayReasons.Test2.NO_ANCHOR))
            parts.add("loops ≥ τ in its own standalone gravel, with the way on them or on their access");
        return parts.isEmpty() ? "a standalone looped core ≥ τ" : String.join("; or ", parts);
    }

    /**
     * V2 (gravel_v2 round 5, b5): the facts behind the verdict, all read from {@link V2Info} (the filter's own arrays),
     * never recomputed: the grid at the way's vertices and why it is grid, then per group of edges not kept as through
     * the mechanism that kept or dropped them (destination piece and its closed gravel trail vs τ, access, link,
     * out-and-back, exit access, gridless unit), then the bottom line.
     */
    private void explainV2(Set<Integer> src, List<Integer> edges, int kA, int kB, int routes) {
        V2Info v2 = vd.v2;
        int tEdges = edges.size();
        // permit closure (input rule, owner 2026-11-26)
        int permit = 0;
        double permitM = 0;
        for (int e : edges)
            if (permitClosed[e]) {
                permit++;
                permitM += ag.lengthM(e);
            }
        if (permit > 0)
            System.out.printf("  Permit: %d/%d edges (%.0fm) closed — effective bicycle access permit on the way or a "
                    + "permit gate (gravel input rule, owner 2026-11-26)%n", permit, tEdges, permitM);

        // the grid at the way's vertices
        System.out.printf("  V2 grid (floor=%.0fm road block, trunk=%.0fm, road+gravel block ≥ floor; access=%.0fm):%n",
                v2.floorM, v2.trunkM, v2.accessM);
        boolean any = false;
        Set<Integer> blocks = new HashSet<>();
        for (int v : new TreeSet<>(src)) {
            List<String> why = new ArrayList<>();
            for (int i = ag.adjBegin(v); i < ag.adjEnd(v); i++) {
                int e = ag.adjEdge(i);
                if (!vd.road[e]) continue;
                String w = v2.gridWhy[e];
                if (w == null) {
                    if (v2.roadBlockId[e] >= 0 && blocks.add(v2.roadBlockId[e]))
                        why.add(String.format("non-grid road (block %.0fm%s)", v2.roadBlockLenM[e],
                                v2.exitVertex[v] ? ", an exit vertex" : ""));
                } else if (w.equals("w55")) {
                    if (blocks.add(v2.roadBlockId[e]))
                        why.add(String.format("grid road: road block %.0fm%s", v2.roadBlockLenM[e],
                                v2.roadBlockQualifies[e] ? " ≥ floor" : ", biconnected to a block ≥ floor"));
                } else if (w.equals("a")) {
                    why.add("grid road: the trunk (rule (a), longest shortest road path ≥ trunk on a unit with no road block ≥ floor)");
                } else {
                    why.add("grid road: in a road+gravel block ≥ floor (rule (c))");
                }
            }
            if (v2.cGridVertex[v]) why.add("grid vertex of a road+gravel block ≥ floor (rule (c))");
            if (why.isEmpty()) continue;
            any = true;
            System.out.printf("    node %s: %s%n", at(v), String.join("; ", new java.util.LinkedHashSet<>(why)));
        }
        if (!any) System.out.println("    (no road and no grid vertex at this way's vertices)");
        int u = ag.nodeA(edges.get(0));
        System.out.printf("    its unit (TARGET + backbone roads + admitted connectors) has grid: %s%n",
                v2.unitHasGrid[v2.unitOf[u]] ? "yes" : "NO — nothing is kept on it (rule 5)");

        // per edge not kept as through: the mechanism
        Map<String, List<Integer>> byMech = new TreeMap<>();
        for (int e : edges) {
            if (vd.keptA[e] || permitClosed[e] || ag.isRemoved(e)) continue;
            String mech = v2.mech[e] == null ? "UNEXPLAINED" : v2.mech[e];
            if (v2.exitBehindDropped[e]) mech = "EXIT_BEHIND";
            if (!"DEST".equals(mech) && !vd.keptB[e] && !v2.exitBehindDropped[e]
                    && v2.pieceOfEdge[e] >= 0 && v2.suppressed.contains(v2.pieceOfEdge[e]))
                mech = "OUT_AND_BACK";
            byMech.computeIfAbsent(mech, k -> new ArrayList<>()).add(e);
        }
        int mismatches = 0;
        for (Map.Entry<String, List<Integer>> g : byMech.entrySet()) {
            double m = 0;
            for (int e : g.getValue()) {
                m += ag.lengthM(e);
                boolean keptByMech = g.getKey().equals("DEST") || g.getKey().equals("ACCESS") || g.getKey().equals("THROUGH");
                if (keptByMech != vd.keptB[e]) mismatches++;
            }
            System.out.printf("  %s: %d edge(s), %.0fm — %s%n", g.getKey(), g.getValue().size(), m,
                    mechText(g.getKey(), g.getValue()));
            Set<Integer> ps = piecesOf(g.getValue());
            for (int p : ps) System.out.println("      " + pieceText(p));
            int bridges = 0;
            for (int e : g.getValue()) if (v2.pieceOfEdge[e] < 0) bridges++;
            if (bridges > 0)
                System.out.printf("      %d edge(s) on no loop structure (bridges of the carrier: a stick or a dead end)%n",
                        bridges);
        }
        if (mismatches > 0)
            System.out.printf("    TOOL MISMATCH: the mechanism disagrees with keptB on %d edge(s); trust keptB%n", mismatches);

        // bottom line
        int dropped = tEdges - kA - kB;
        if (kA > 0 || kB > 0) {
            List<String> parts = new ArrayList<>();
            if (kA > 0) parts.add("through (two independent routes to the grid)" + count(kA, tEdges));
            if (kB > 0) parts.add("as a destination, its access or a link between destinations" + count(kB, tEdges));
            System.out.println("  >>> KEPT " + String.join(" and ", parts) + ".");
            if (dropped > 0) System.out.println("      " + dropped + "/" + tEdges + " edges DROPPED: " + droppedGroups(byMech));
        } else {
            System.out.println("  >>> DROPPED — " + (routes == 0 ? "no route" : "only " + routes + " independent route")
                    + " to the grid; " + (byMech.isEmpty() ? "permit closed" : droppedGroups(byMech)) + ".");
        }
    }

    private String droppedGroups(Map<String, List<Integer>> byMech) {
        List<String> out = new ArrayList<>();
        for (Map.Entry<String, List<Integer>> g : byMech.entrySet()) {
            String k = g.getKey();
            if (k.equals("DEST") || k.equals("ACCESS") || k.equals("THROUGH")) continue;
            out.add(k + " (" + g.getValue().size() + " edges)");
        }
        return out.isEmpty() ? "permit closed" : String.join(", ", out);
    }

    private String mechText(String mech, List<Integer> edges) {
        V2Info v2 = vd.v2;
        switch (mech) {
            case "DEST":
                return String.format("KEPT: on a destination, a loop structure whose longest closed gravel trail is ≥ τ %.0fm",
                        v2.tauM);
            case "ACCESS": {
                boolean exit = false;
                for (int e : edges) exit |= v2.exitKept[e];
                return exit ? "KEPT: the access from a destination to an exit (a non-grid road network with ≥ access m "
                        + "of road on loops)" : "KEPT: on the link between a destination and the grid (or a through way)";
            }
            case "THROUGH":
                return "KEPT: on the link between two destinations, in a part with no grid link of its own";
            case "NO_TRAIL_OR_SIDE":
                return "DROPPED: on no destination and on no link between the grid and destinations (the loop "
                        + "structure line below says why it is no destination)";
            case "OUT_AND_BACK":
                return String.format("DROPPED: its destination is a leaf whose pendant is longer than %.1f × its longest "
                        + "closed trail (out-and-back, rule 4)", v2.ratio);
            case "EXIT_BEHIND":
                return "DROPPED: access to an exit whose road network reaches the grid only through the cluster";
            case "GRIDLESS":
                return "DROPPED: its unit has no grid (rule 5)";
            default:
                return "TOOL MISMATCH: no mechanism recorded for a carrier edge";
        }
    }

    private Set<Integer> piecesOf(List<Integer> edges) {
        Set<Integer> out = new TreeSet<>();
        for (int e : edges) if (vd.v2.pieceOfEdge[e] >= 0) out.add(vd.v2.pieceOfEdge[e]);
        return out;
    }

    /** The piece row (only pieces with ≥ τ of gravel have one) and, when suppressed, its out-and-back row. */
    private String pieceText(int p) {
        V2Info v2 = vd.v2;
        for (double[] r : v2.pieces) {
            if ((int) r[0] != p) continue;
            boolean trail = r[3] >= v2.tauM, sup = v2.suppressed.contains(p);
            String why = r[5] == 1 ? " → destination"
                    : !trail ? " → no destination (trail < τ)"
                    : sup ? " → no destination (out-and-back, below)"
                    : " → no destination: a unit at its vertices has no grid (rule 5)";
            String s = String.format("loop structure #%d: %d edges, gravel %.0fm, closed gravel trail %s%.0fm%s",
                    p, (int) r[1], r[2], r[4] == 1 ? "" : "≥ ", r[3], why);
            for (double[] o : v2.outAndBack)
                if ((int) o[0] == p)
                    s += String.format("; out-and-back (round %d): pendant %.0fm (gravel %.0f, road %.0f, connector %.0f) "
                                    + "/ loop %.0fm = %.2f > %.1f", (int) o[1], o[3], o[4], o[5], o[6], o[2], o[7],
                            v2.ratio);
            return s;
        }
        return String.format("loop structure #%d: less than τ %.0fm of gravel in all", p, v2.tauM);
    }

    private static long[] parseWays(String s) {
        String[] p = s.split(",");
        long[] out = new long[p.length];
        for (int i = 0; i < p.length; i++) out[i] = Long.parseLong(p[i].trim());
        return out;
    }
}
