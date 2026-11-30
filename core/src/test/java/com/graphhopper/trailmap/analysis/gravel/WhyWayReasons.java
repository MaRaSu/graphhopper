package com.graphhopper.trailmap.analysis.gravel;

import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilter;
import com.graphhopper.trailmap.analysis.gravel.prune.V2Info;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRole;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * The facts behind {@link GravelWhyWayTest}'s reason lines, per edge: how many independent routes an edge has to the
 * grid (Test 1) and to its standalone anchors (Test 2), and why a standalone edge is dropped. Counted by
 * {@link DisjointRoutes} on the same edges and anchors as the filter, so every count can be checked against the
 * verdict: {@link #test1Agrees} / {@link #test2Agrees} are false only when the tool itself is wrong.
 */
final class WhyWayReasons {

    /** The bike-rideable network of the base graph (a superset of the analysis graph). */
    interface Reality {
        void edges(int node, EdgeSink sink);

        long wayId(int ghEdge);
    }

    interface EdgeSink {
        void edge(int ghEdge, int to, double lengthM);
    }

    /** Why a standalone edge (gravel not kept by Test 1) is or isn't kept by Test 2. */
    enum Test2 {KEPT, TAIL_PRUNED, CORE_BELOW_TAU, DEAD_END, NO_ANCHOR, UNEXPLAINED}

    final AnalysisGraph ag;
    final GravelNetworkFilter.Verdict vd;
    final double tau;
    private final boolean[] tailPruned;
    private final double connectorBudget;
    /** Edges a case-A route may use: backbone roads, gravel and admitted connectors. */
    final boolean[] active;
    /** Standalone gravel: gravel not kept by Test 1. */
    final boolean[] r2;
    final boolean[] gridNode;
    /** Case-B anchors: vertices of qualifying cores, of the kept network, and admitted exits. */
    final boolean[] anchor;
    /** Road exits the filter admits (a subset of {@link V2Info#exitVertex}); all false under LEGACY. */
    final boolean[] admittedExit;
    private final boolean[] attachNode;
    private int[] agOfGh = {};

    /**
     * @param tau             as given to the filter (infinite = case B off)
     * @param tailPruned      edges V2 tail pruning removed from keptB
     * @param connectorBudget the connector resolver's cost budget
     */
    WhyWayReasons(AnalysisGraph ag, GravelNetworkFilter.Verdict vd, double tau, boolean[] tailPruned,
                  double connectorBudget) {
        this.ag = ag;
        this.vd = vd;
        this.tau = tau;
        this.tailPruned = tailPruned;
        this.connectorBudget = connectorBudget;
        final int m = ag.edgeCount(), n = ag.nodeCount();
        active = new boolean[m];
        r2 = new boolean[m];
        gridNode = new boolean[n];
        anchor = new boolean[n];
        admittedExit = new boolean[n];
        attachNode = new boolean[n];
        int maxGh = -1;
        for (int e = 0; e < m; e++) {
            active[e] = vd.road[e] || vd.gravel[e] || isAdmittedConnector(e);
            r2[e] = vd.gravel[e] && !vd.keptA[e];
            if (vd.gridEdge[e]) mark(gridNode, e);
            if (vd.gridEdge[e] || vd.keptA[e]) mark(anchor, e);
            if (inQualifyingCore(e)) mark(anchor, e);
            if (ag.role(e) == EdgeRole.TARGET || ag.role(e) == EdgeRole.ANCHOR) mark(attachNode, e);
            maxGh = Math.max(maxGh, ag.ghEdgeId(e));
        }
        agOfGh = new int[maxGh + 1];
        Arrays.fill(agOfGh, -1);
        for (int e = 0; e < m; e++) agOfGh[ag.ghEdgeId(e)] = e;
        // V2: case A's grid vertices also include the vertices of qualifying road+gravel blocks (rule (c)), where no
        // grid road may touch them (GravelNetworkFilterV2.grid). Test 2 is legacy only: V2 is explained from V2Info.
        if (vd.v2 != null)
            for (int v = 0; v < n; v++) if (vd.v2.cGridVertex[v]) gridNode[v] = anchor[v] = true;
    }

    private void mark(boolean[] nodes, int e) {
        nodes[ag.nodeA(e)] = true;
        nodes[ag.nodeB(e)] = true;
    }

    boolean isAdmittedConnector(int e) {
        return ag.role(e) == EdgeRole.CONNECTOR && !ag.isRemoved(e);
    }

    /** The looped core of the standalone cluster at this node. */
    double coreLen(int node) {
        return vd.standaloneCoreLenByNode == null ? 0 : vd.standaloneCoreLenByNode[node];
    }

    private boolean inQualifyingCore(int e) {
        return vd.standaloneCore != null && vd.standaloneCore[e] && coreLen(ag.nodeA(e)) >= tau;
    }

    /** Component representative per node over the given edges, -1 for a node on none of them. */
    private int[] components(boolean[] edges) {
        int[] comp = new int[ag.nodeCount()];
        Arrays.fill(comp, -1);
        ArrayDeque<Integer> q = new ArrayDeque<>();
        for (int e = 0; e < ag.edgeCount(); e++) {
            if (!edges[e] || comp[ag.nodeA(e)] >= 0) continue;
            int root = ag.nodeA(e);
            comp[root] = root;
            q.add(root);
            while (!q.isEmpty()) {
                int u = q.poll();
                for (int i = ag.adjBegin(u); i < ag.adjEnd(u); i++) {
                    if (!edges[ag.adjEdge(i)]) continue;
                    int w = ag.other(ag.adjEdge(i), u);
                    if (comp[w] < 0) {
                        comp[w] = root;
                        q.add(w);
                    }
                }
            }
        }
        return comp;
    }

    private DisjointRoutes.Net net(boolean[] edges) {
        return (node, sink) -> {
            for (int i = ag.adjBegin(node); i < ag.adjEnd(node); i++) {
                int e = ag.adjEdge(i);
                if (edges[e]) sink.arc(e, ag.other(e, node), 0);
            }
        };
    }

    // ------------------------------------------------------------------ Test 1

    /** Routes from both ends of the edge to two distinct grid junctions, sharing no junction. */
    DisjointRoutes test1(int e) {
        return DisjointRoutes.find(net(active), v -> gridNode[v], ag.nodeA(e), ag.nodeB(e), e, true);
    }

    boolean test1Agrees(int e, DisjointRoutes r) {
        return (r.count == 2) == vd.keptA[e];
    }

    /** With one route: the edge nearest the grid whose removal alone leaves none, or -1 (then see the cut). */
    int cutEdge(int e, DisjointRoutes r) {
        List<DisjointRoutes.Step> route = r.routes.get(0);
        for (int i = route.size() - 1; i >= 0; i--)
            if (!DisjointRoutes.reaches(net(active), v -> gridNode[v], ag.nodeA(e), ag.nodeB(e), e, route.get(i).edge))
                return route.get(i).edge;
        return -1;
    }

    /** As {@link #test1}, on the bike graph; of all such routes, the ones with the fewest metres outside the analysis. */
    DisjointRoutes real(int e, Reality reality) {
        DisjointRoutes.Net net = (node, sink) -> reality.edges(node,
                (gh, to, len) -> sink.arc(gh, to, usedByAnalysis(gh) ? 0 : len));
        return DisjointRoutes.find(net, v -> v < gridNode.length && gridNode[v], ag.nodeA(e), ag.nodeB(e),
                ag.ghEdgeId(e), true);
    }

    private int agEdge(int gh) {
        return gh < agOfGh.length ? agOfGh[gh] : -1;
    }

    private boolean usedByAnalysis(int gh) {
        return agEdge(gh) >= 0 && active[agEdge(gh)];
    }

    /** The stretches of the bike-graph routes the analysis doesn't use, each with its class; one line per stretch. */
    List<String> outsideAnalysis(DisjointRoutes real, Reality reality) {
        List<String> out = new ArrayList<>();
        for (List<DisjointRoutes.Step> route : real.routes) {
            String kind = null;
            Map<Long, Double> ways = new LinkedHashMap<>();
            double cost = 0;
            int lastNode = -1;
            for (DisjointRoutes.Step s : route) {
                String k = usedByAnalysis(s.edge) ? null : kind(s.edge);
                // a connector corridor ends at every node of the real network, as in ConnectorResolver
                boolean newCorridor = CONNECTOR.equals(k) && attachNode[s.from];
                if (kind != null && (!kind.equals(k) || newCorridor || lastNode != s.from)) {
                    out.add(stretch(kind, ways, cost));
                    ways.clear();
                    cost = 0;
                }
                kind = k;
                lastNode = s.to;
                if (k == null) continue;
                double[] len = {0};
                reality.edges(s.from, (gh, to, l) -> {
                    if (gh == s.edge) len[0] = l;
                });
                ways.merge(reality.wayId(s.edge), len[0], Double::sum);
                if (CONNECTOR.equals(k)) cost += ag.lengthM(agEdge(s.edge)) * ag.connectorWeight(agEdge(s.edge));
            }
            if (kind != null) out.add(stretch(kind, ways, cost));
        }
        return out;
    }

    private static final String CONNECTOR = "connector that isn't admitted";

    private String kind(int gh) {
        int e = agEdge(gh);
        if (e < 0) return "IGNORED at classification";
        if (ag.role(e) == EdgeRole.CONNECTOR) return CONNECTOR;
        return ag.role(e) + " that is no backbone road (it never carries a route)";
    }

    private String stretch(String kind, Map<Long, Double> ways, double cost) {
        StringBuilder sb = new StringBuilder(kind).append(": ");
        double total = 0;
        int i = 0;
        for (Map.Entry<Long, Double> w : ways.entrySet()) {
            sb.append(i++ == 0 ? "" : ", ").append("way ").append(w.getKey())
                    .append(String.format(" (%.0fm)", w.getValue()));
            total += w.getValue();
        }
        sb.append(String.format(" = %.0fm", total));
        if (CONNECTOR.equals(kind))
            // a whole corridor within the budget holds an admitted edge, so such a stretch is only part of one
            sb.append(String.format(cost > connectorBudget
                    ? "; this stretch costs %.0f, the budget for a corridor is %.0f"
                    : "; this stretch costs %.0f (budget for a corridor %.0f) but is no corridor of its own: "
                    + "it joins admitted connectors or another stretch", cost, connectorBudget));
        return sb.toString();
    }

    // ------------------------------------------------------------------ Test 2

    /** Routes from both ends of a standalone edge, over standalone gravel, to two distinct anchors, sharing no edge. */
    DisjointRoutes test2(int e) {
        return DisjointRoutes.find(net(r2), v -> anchor[v], ag.nodeA(e), ag.nodeB(e), e, false);
    }

    /** Case B before tail pruning keeps exactly the edges with two routes. */
    boolean test2Agrees(int e, DisjointRoutes r) {
        return Double.isInfinite(tau) || (r.count == 2) == (vd.keptB[e] || tailPruned[e]);
    }

    Test2 test2Reason(int e, DisjointRoutes r) {
        if (vd.keptB[e]) return Test2.KEPT;
        if (tailPruned[e]) return Test2.TAIL_PRUNED;
        if (coreLen(ag.nodeA(e)) < tau) return Test2.CORE_BELOW_TAU;
        return r.count == 0 ? Test2.NO_ANCHOR : r.count == 1 ? Test2.DEAD_END : Test2.UNEXPLAINED;
    }

    /** The standalone clusters (as the filter joins them) the given standalone edges belong to: their edge sets. */
    List<Set<Integer>> clusters(List<Integer> edges) {
        boolean kc = false;   // legacy Test 2 only: clusters over gravel alone
        List<Set<Integer>> out = new ArrayList<>();
        Set<Integer> done = new HashSet<>();
        for (int s : edges) {
            if (done.contains(s)) continue;
            Set<Integer> cluster = new HashSet<>();
            Set<Integer> seen = new HashSet<>();
            ArrayDeque<Integer> q = new ArrayDeque<>();
            q.add(ag.nodeA(s));
            seen.add(ag.nodeA(s));
            while (!q.isEmpty()) {
                int u = q.poll();
                for (int i = ag.adjBegin(u); i < ag.adjEnd(u); i++) {
                    int e = ag.adjEdge(i);
                    if (!r2[e] && !(kc && isAdmittedConnector(e))) continue;
                    if (r2[e]) cluster.add(e);
                    int w = ag.other(e, u);
                    if (seen.add(w)) q.add(w);
                }
            }
            done.addAll(cluster);
            out.add(cluster);
        }
        return out;
    }
}
