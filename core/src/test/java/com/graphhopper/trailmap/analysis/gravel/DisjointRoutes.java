package com.graphhopper.trailmap.analysis.gravel;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;
import java.util.Set;
import java.util.function.IntPredicate;

/**
 * Independent routes from ONE edge to a set of target nodes, for the why-way diagnostic: at most two, one leaving
 * through each end of the edge, never using the edge itself, ending at two DISTINCT targets.
 *
 * <p>A maximum flow (two augmentations) of minimum cost, written without the filter's own primitives, so it checks
 * the filter instead of repeating it. Two routes exist iff the edge lies on a cycle through a virtual node joined to
 * every target:</p>
 * <ul>
 * <li>vertex-disjoint: the filter's case A (biconnected to the grid vertices);</li>
 * <li>edge-disjoint: the filter's case B walk (2-edge-connected to the case-B anchors).</li>
 * </ul>
 *
 * <p>The ends are separate sources on purpose: counting routes from the junction a dead-end stub hangs on gives
 * that junction's routes, not the stub's.</p>
 */
final class DisjointRoutes {

    interface Net {
        /** Reports every edge at {@code node} that a route may use. */
        void arcs(int node, ArcSink sink);
    }

    interface ArcSink {
        /** @param cost ≥ 0; the routes found have the least total cost */
        void arc(int edge, int to, double cost);
    }

    /** Where every route passes when there is exactly one ({@link #cutNode} is the node, or -1). */
    enum Cut {
        /** Not applicable: zero or two routes. */
        NONE,
        /** One end reaches no target without the edge: a dead end. {@link #cutNode} = the end routes leave through. */
        DEAD_END,
        /** Every route passes junction {@link #cutNode}. */
        JUNCTION,
        /** Every route passes one edge, {@link #cutEdge}. */
        EDGE,
        /** {@link #cutNode} is the only target the routes reach. */
        ONE_TARGET
    }

    /** One step of a route. */
    static final class Step {
        final int edge, from, to;

        Step(int edge, int from, int to) {
            this.edge = edge;
            this.from = from;
            this.to = to;
        }
    }

    /** 0, 1 or 2. */
    int count;
    /**
     * The routes, each from an end of the edge to its target; a route of no steps ends where it starts. Two
     * edge-disjoint routes are counted only, not listed.
     */
    final List<List<Step>> routes = new ArrayList<>();
    /** The target the first search reached, -1 without a route. */
    int firstTarget = -1;
    /** Total cost of the {@link #routes}. */
    double cost;
    Cut cut = Cut.NONE;
    /** The cut nearest the edge (several may exist further on). */
    int cutNode = -1, cutEdge = -1;

    private static final int T = -1, SOURCE = -2, NO_EDGE = -1;

    private final Net net;
    private final IntPredicate target;
    private final int u, v, blocked;
    private final boolean vertexDisjoint;

    // the first route as flow
    private final Map<Integer, Step> next = new HashMap<>();   // node -> the route's step leaving it
    private final Map<Integer, Step> prev = new HashMap<>();   // node -> the route's step entering it
    private final Set<Integer> onRoute = new HashSet<>(), routeEdges = new HashSet<>();
    private int routeStart = -1, routeEnd = -1;

    // search state
    private Map<Integer, Double> dist, potential = new HashMap<>();
    private Map<Integer, Integer> parent, parentEdge;
    private Set<Integer> settled;
    private PriorityQueue<double[]> queue;
    private double potentialDefault = 0, seq;

    private DisjointRoutes(Net net, IntPredicate target, int u, int v, int blocked, boolean vertexDisjoint) {
        this.net = net;
        this.target = target;
        this.u = u;
        this.v = v;
        this.blocked = blocked;
        this.vertexDisjoint = vertexDisjoint;
    }

    /**
     * @param u       one end of the edge
     * @param v       the other end
     * @param blocked the edge itself
     */
    static DisjointRoutes find(Net net, IntPredicate target, int u, int v, int blocked, boolean vertexDisjoint) {
        DisjointRoutes r = new DisjointRoutes(net, target, u, v, blocked, vertexDisjoint);
        r.solve();
        return r;
    }

    /** Whether any target is reachable from either node without the two edges. */
    static boolean reaches(Net net, IntPredicate target, int u, int v, int blockedA, int blockedB) {
        Set<Integer> seen = new HashSet<>();
        java.util.ArrayDeque<Integer> q = new java.util.ArrayDeque<>();
        for (int s : new int[]{u, v}) if (seen.add(s)) q.add(s);
        while (!q.isEmpty()) {
            int x = q.poll();
            if (target.test(x)) return true;
            net.arcs(x, (edge, to, c) -> {
                if (edge != blockedA && edge != blockedB && seen.add(to)) q.add(to);
            });
        }
        return false;
    }

    private void solve() {
        if (!search()) return;
        double d1 = dist.get(T);
        List<Step> first = new ArrayList<>();
        List<int[]> states = trace();                 // {state, edge} from the source to T
        routeStart = states.get(0)[0] >> 1;
        int at = routeStart;
        for (int[] s : states) {
            if (s[0] == T) break;
            if (s[1] >= 0) {
                first.add(new Step(s[1], at, s[0] >> 1));
                at = s[0] >> 1;
            }
        }
        routeEnd = at;
        firstTarget = at;
        onRoute.add(routeStart);
        for (Step s : first) {
            next.put(s.from, s);
            prev.put(s.to, s);
            onRoute.add(s.to);
            routeEdges.add(s.edge);
        }
        count = 1;
        cost = d1;

        // potentials for the second search: distances of the first, capped at T's (its queue stopped there)
        for (Map.Entry<Integer, Double> e : dist.entrySet())
            if (settled.contains(e.getKey())) potential.put(e.getKey(), Math.min(e.getValue(), d1));
        potentialDefault = d1;
        if (!search()) {
            routes.add(first);
            findCut(first);
            return;
        }
        count = 2;
        if (!vertexDisjoint) return;
        // add the second route's steps; a step back over the first route cancels it. Every node then has at most one
        // step leaving it, so the two routes are read off from the two ends.
        Map<Integer, Step> flow = new HashMap<>();
        for (Step s : first) flow.put(s.edge, s);
        int from = -1;
        for (int[] s : trace()) {
            if (s[0] == T) break;
            int node = s[0] >> 1;
            if (s[1] >= 0) {
                if (flow.containsKey(s[1])) flow.remove(s[1]);
                else flow.put(s[1], new Step(s[1], from, node));
            }
            from = node;
        }
        cost = 0;
        Map<Integer, Step> out = new HashMap<>();
        for (Step s : flow.values()) out.put(s.from, s);
        for (int s : new int[]{u, v}) {
            List<Step> route = new ArrayList<>();
            for (Step st = out.get(s); st != null; st = out.get(st.to)) {
                route.add(st);
                cost += costOf(st);
            }
            routes.add(route);
        }
    }

    private double costOf(Step s) {
        double[] c = {0};
        net.arcs(s.from, (edge, to, cst) -> {
            if (edge == s.edge) c[0] = cst;
        });
        return c[0];
    }

    /** Shortest augmenting path over states 2·node (entering) and 2·node+1 (leaving). */
    private boolean search() {
        dist = new HashMap<>();
        parent = new HashMap<>();
        parentEdge = new HashMap<>();
        settled = new HashSet<>();
        queue = new PriorityQueue<>((a, b) -> a[0] != b[0] ? Double.compare(a[0], b[0]) : Double.compare(a[1], b[1]));
        for (int s : u == v ? new int[]{u} : new int[]{u, v})
            if (s != routeStart) relax(SOURCE, 0, s * 2, NO_EDGE, 0);
        while (!queue.isEmpty()) {
            int st = (int) queue.poll()[2];
            if (!settled.add(st)) continue;
            if (st == T) return true;
            double d = dist.get(st);
            int x = st >> 1;
            boolean on = onRoute.contains(x);
            if ((st & 1) == 0) {                                  // entering x
                if (!vertexDisjoint || !on) relax(st, d, st + 1, NO_EDGE, 0);
                Step p = prev.get(x);                             // undo the first route's step into x
                if (p != null) relax(st, d, p.from * 2 + 1, p.edge, -costOf(p));
            } else {                                              // leaving x
                if (!vertexDisjoint || on) relax(st, d, st - 1, NO_EDGE, 0);
                if (target.test(x) && x != routeEnd) relax(st, d, T, NO_EDGE, 0);
                net.arcs(x, (edge, to, c) -> {
                    if (edge != blocked && !routeEdges.contains(edge)) relax(st, d, to * 2, edge, c);
                });
            }
        }
        return false;
    }

    private double pot(int state) {
        return state == SOURCE ? 0 : potential.getOrDefault(state, potentialDefault);
    }

    private void relax(int from, double d, int to, int edge, double c) {
        double nd = d + Math.max(0, c + pot(from) - pot(to));
        Double old = dist.get(to);
        if (old != null && old <= nd) return;
        dist.put(to, nd);
        parent.put(to, from);
        parentEdge.put(to, edge);
        queue.add(new double[]{nd, seq++, to});
    }

    private List<int[]> trace() {
        List<int[]> out = new ArrayList<>();
        for (int s = T; s != SOURCE; s = parent.get(s)) out.add(0, new int[]{s, parentEdge.get(s)});
        return out;
    }

    /** One route: the only saturated step out of what the failed second search reached. */
    private void findCut(List<Step> first) {
        if (!settled.contains(routeStart * 2)) {
            cut = Cut.DEAD_END;
            cutNode = routeStart;
            return;
        }
        int x = routeStart;
        for (int i = 0; ; i++) {
            if (!settled.contains(x * 2 + 1)) {
                cut = x == routeEnd ? Cut.ONE_TARGET : Cut.JUNCTION;
                cutNode = x;
                return;
            }
            if (i == first.size()) break;
            Step s = first.get(i);
            if (!settled.contains(s.to * 2)) {
                cut = Cut.EDGE;
                cutEdge = s.edge;
                return;
            }
            x = s.to;
        }
        cut = Cut.ONE_TARGET;
        cutNode = x;
    }
}
