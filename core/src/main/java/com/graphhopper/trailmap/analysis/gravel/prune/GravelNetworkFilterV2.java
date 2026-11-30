/*
 * Trailmap - Gravel Segment Analysis
 *
 * Network filter, V2 = gravel_v2 round 5's candidate b5 (algo/gravel_v2/rounds/5/b5/report.md; owner review page v14,
 * 2026-11-30: "looks right"; port: "making sure prod code delivers same output as experiment round 5"). It replaces the
 * W54/W55 V2 (owner 2026-11-30: "Why keep v2? It was never used in production, it is broken. Old v2 code is in git").
 * Ported from the prototype hq-exp gravel_v2/b4 (prototype/gravel_v2/b2/B3Test.java with -Db.gridB=false
 * -Db.exits=true -Db.gridC=v53 -Db.gridless=true -Db.exitBehind=true -Db.unit=true, and its helpers), rule for rule.
 *
 * The rules, with the owner's decisions they come from (algo/gravel_v2/LOG.md):
 *  1. Input: the analysis graph as the import builds it (REFUSE and ASK gates closed) with every permit way and permit
 *     gate closed (GravelSegmentTool.closePermit; owner 2026-11-26), connectors resolved at the usual budget.
 *  2. Grid: W55's road grid (road biconnected blocks ≥ floor, and the road edges biconnected to them), plus
 *     (a) on a unit with no W55 grid, the longest shortest road path when it is ≥ the trunk length (15 km; owner
 *     2026-11-26), plus (c) on every unit, every biconnected block of gravel + backbone road with ≥ 2 edges and
 *     ≥ floor of road and gravel together (A86 "roads do count", A87 item 1, qA "a gravel-only ≥ 10 km loop is grid").
 *     A unit is a connected component of TARGET + backbone roads + admitted connectors after the closures: only a link
 *     a user can ride joins anything (A87 item 2).
 *  3. Through (keptA): gravel 2-vertex-connected to two distinct grid vertices over road + gravel + connectors.
 *  4. Destinations: a 2-edge-connected piece of the carrier (non-grid road, gravel not through, connectors) whose
 *     longest closed gravel trail (no edge twice, junctions may repeat) is ≥ τ (A74). Kept: destination pieces and
 *     the blocks on the block-cut path between two terminals (the grid ρ, destinations); a destination's access may also
 *     end at an exit (a non-grid road network with ≥ access m of road on loops) unless that network reaches the grid
 *     only through the cluster (A86 item 3, A83 item 2).
 *  5. A unit with no grid keeps nothing (A86 item 2, v5.2 C1).
 *  6. Out-and-back (owner 2026-11-26): a destination that is a leaf of the grid's bridge tree stops being one when its
 *     pendant (bridges up to the first terminal or branch) is longer than ratio × its longest closed trail; repeated to
 *     a fixpoint.
 * Values: τ (gravel.size_threshold_m), floor 10 km, access 3 km, trunk 15 km, ratio 2.5.
 */
package com.graphhopper.trailmap.analysis.gravel.prune;

import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRole;

import java.util.*;

/**
 * Keeps a GRAVEL edge iff it is through (case A, keptA) or kept as a destination, the link between destinations or a
 * destination's access (keptB). See the file header for the rules and their sources.
 */
public class GravelNetworkFilterV2 implements NetworkFilter {

    private final AnalysisGraph g;
    /** τ: the longest closed gravel trail a piece needs to be a destination. */
    private final double tau;
    /** The floor: a road block (W55 grid) or a road+gravel block (rule (c)) of at least this many metres is grid. */
    private final double floorM;
    /** An exit's road component needs at least this much road on loops. */
    private final double accessM;
    /** Rule (a): the longest shortest road path of a unit with no W55 grid is grid when at least this long. */
    private final double trunkM;
    /** Rule 4: a leaf destination drops when pendant / loop exceeds this. */
    private final double ratio;

    public GravelNetworkFilterV2(AnalysisGraph g, double tau, double floorM, double accessM, double trunkM,
                                 double ratio) {
        for (double v : new double[]{floorM, accessM, trunkM, ratio})
            if (Double.isNaN(v) || Double.isInfinite(v) || v < 0)
                throw new IllegalArgumentException("V2 lengths and ratio must be finite and >= 0, got " + v);
        this.g = g;
        this.tau = tau;
        this.floorM = floorM;
        this.accessM = accessM;
        this.trunkM = trunkM;
        this.ratio = ratio;
    }

    // ------------------------------------------------------------------------------------------------ state of a run

    private boolean[] road, gravel, conn, grid, gridV, keptA;
    private boolean[] cV;
    private int[] unitRoot;
    private boolean[] unitGridded;
    /** piece id → {longest closed trail m, exact 1/0}; pieces do not depend on the suppressed set. */
    private final Map<Integer, double[]> loop = new HashMap<>();
    private boolean[] exitBehindDropped;

    @Override
    public GravelNetworkFilter.Verdict analyze() {
        final int m = g.edgeCount(), n = g.nodeCount();
        road = new boolean[m];
        gravel = new boolean[m];
        conn = new boolean[m];
        for (int e = 0; e < m; e++) {
            if (g.isRemoved(e)) continue;
            if (g.role(e) == EdgeRole.TARGET) gravel[e] = true;
            else if (g.role(e) == EdgeRole.ANCHOR && g.isBackbone(e)) road[e] = true;
            else if (g.role(e) == EdgeRole.CONNECTOR) conn[e] = true;
        }

        // W55 grid: road edges biconnected to the vertices of road blocks with >= 2 edges and >= floor of road
        FilterPrimitives.Blocks blocks = FilterPrimitives.roadBlocks(g, road);
        boolean[] blockQualifies = new boolean[m];
        double[] blockLen = new double[m];
        boolean[] qualVtx = new boolean[n];
        for (int e = 0; e < m; e++) {
            int bl = blocks.blockOf[e];
            if (bl < 0) continue;
            blockLen[e] = blocks.blkLen[bl];
            blockQualifies[e] = blocks.blkEdges[bl] >= 2 && blocks.blkLen[bl] >= floorM;
            if (blockQualifies[e]) qualVtx[g.nodeA(e)] = qualVtx[g.nodeB(e)] = true;
        }
        boolean[] gridW55 = FilterPrimitives.keepBiconnectedToAnchor(g, road, qualVtx);
        String[] why = grid(gridW55);

        // case A: gravel biconnected to grid vertices over road + gravel + connectors
        boolean[] activeA = new boolean[m];
        for (int e = 0; e < m; e++) activeA[e] = road[e] || gravel[e] || conn[e];
        boolean[] caseA = FilterPrimitives.keepBiconnectedToAnchor(g, activeA, gridV);
        keptA = new boolean[m];
        for (int e = 0; e < m; e++) keptA[e] = gravel[e] && caseA[e];

        // destinations + out-and-back fixpoint
        Set<Integer> sup = new TreeSet<>();
        List<double[]> rows = new ArrayList<>();
        Out o = candidate(sup);
        int round = 0;
        while (true) {
            round++;
            int added = 0;
            for (double[] x : pendant(o)) {
                if (x[7] > ratio && !sup.contains((int) x[0])) {
                    double[] y = x.clone();
                    y[1] = round;
                    rows.add(y);
                    sup.add((int) x[0]);
                    added++;
                }
            }
            if (added == 0) break;
            o = candidate(sup);
        }

        boolean[] keptB = new boolean[m], core = new boolean[m];
        for (int e = 0; e < m; e++) {
            keptB[e] = o.kept[e];
            core[e] = gravel[e] && "DEST".equals(o.mech[e]);
        }
        List<double[]> pieces = new ArrayList<>();
        for (double[] p : o.pieces) {
            double[] lp = loop.get((int) p[0]);
            pieces.add(new double[]{p[0], p[1], p[2], p[3], p[4], p[5], lp == null ? 0 : lp[0], lp == null ? 0 : lp[1]});
        }
        V2Info v2 = new V2Info(why, cV, unitRoot, unitGridded, blocks.blockOf, blockLen, blockQualifies, o.pieceOfEdge,
                pieces, sup, rows, o.mech, o.exitV, o.exitKeep, exitBehindDropped, o.connOut, tau, floorM, accessM,
                trunkM, ratio, round);
        return new GravelNetworkFilter.Verdict(road, gravel, grid, keptA, keptB, core, null, v2);
    }

    /** Removes the gravel that is neither through nor kept, and the admitted connectors not in the output. */
    @Override
    public int filter(GravelNetworkFilter.Verdict v) {
        int removed = 0;
        for (int e = 0; e < g.edgeCount(); e++) {
            if (v.gravel[e] && !v.keptA[e] && !v.keptB[e]) {
                g.remove(e);
                removed++;
            } else if (v.v2 != null && !g.isRemoved(e) && g.role(e) == EdgeRole.CONNECTOR && !v.v2.connOut[e]) {
                g.remove(e);
            }
        }
        return removed;
    }

    /** Run the filter. Returns the number of GRAVEL analysis edges removed. */
    public int filter() {
        return filter(analyze());
    }

    // ------------------------------------------------------------------------------------------------------- grid

    /**
     * Rule 2. Sets {@link #grid} (road edges), {@link #cV}, {@link #gridV} (grid road vertices plus (c) vertices), the
     * units and whether each has grid. Returns why each road edge is grid.
     */
    private String[] grid(boolean[] gridW55) {
        final int n = g.nodeCount(), m = g.edgeCount();
        boolean[] w55V = new boolean[n];
        for (int e = 0; e < m; e++)
            if (gridW55[e]) w55V[g.nodeA(e)] = w55V[g.nodeB(e)] = true;
        // units: components of TARGET + backbone roads + admitted connectors after the closures (A87 item 2)
        DisjointSet unit = new DisjointSet(n);
        for (int e = 0; e < m; e++)
            if (road[e] || gravel[e] || conn[e]) unit.union(g.nodeA(e), g.nodeB(e));
        boolean[] unitHasW55 = new boolean[n];
        for (int v = 0; v < n; v++) if (w55V[v]) unitHasW55[unit.find(v)] = true;
        DisjointSet rc = new DisjointSet(n);
        for (int e = 0; e < m; e++) if (road[e]) rc.union(g.nodeA(e), g.nodeB(e));
        double[] compLen = new double[n];
        boolean[] isoE = new boolean[m];
        for (int e = 0; e < m; e++)
            if (road[e]) {
                isoE[e] = !unitHasW55[unit.find(g.nodeA(e))];
                compLen[rc.find(g.nodeA(e))] += g.lengthM(e);
            }
        grid = gridW55.clone();
        String[] why = new String[m];
        for (int e = 0; e < m; e++) if (grid[e]) why[e] = "w55";

        // (a) the trunk: on a unit with no W55 grid, every road edge on a shortest path between two vertices of a
        // road component at its diameter D, when D >= trunk
        Map<Integer, List<Integer>> compVerts = new TreeMap<>();
        for (int v = 0; v < n; v++) {
            boolean onRoad = false;
            for (int k = g.adjBegin(v); k < g.adjEnd(v) && !onRoad; k++) {
                int e = g.adjEdge(k);
                onRoad = road[e] && isoE[e];
            }
            if (!onRoad) continue;
            int c = rc.find(v);
            if (compLen[c] < trunkM) continue;
            compVerts.computeIfAbsent(c, k -> new ArrayList<>()).add(v);
        }
        double[] dist = new double[n];
        for (List<Integer> vs : compVerts.values()) {
            double d = 0;
            double[] ecc = new double[vs.size()];
            for (int i = 0; i < vs.size(); i++) {
                int far = roadDijkstra(vs.get(i), dist, vs);
                ecc[i] = dist[far];
                d = Math.max(d, ecc[i]);
            }
            if (d < trunkM) continue;
            final double diameter = d;
            for (int i = 0; i < vs.size(); i++) {
                if (ecc[i] < diameter - 1e-6) continue;
                roadDijkstra(vs.get(i), dist, vs);
                Integer[] ord = vs.toArray(new Integer[0]);
                Arrays.sort(ord, (x, y) -> Double.compare(dist[y], dist[x]));
                Set<Integer> useful = new HashSet<>();
                for (int u : ord) {
                    if (dist[u] >= diameter - 1e-6) {
                        useful.add(u);
                        continue;
                    }
                    for (int k = g.adjBegin(u); k < g.adjEnd(u); k++) {
                        int e = g.adjEdge(k);
                        if (!road[e]) continue;
                        int w = g.other(e, u);
                        if (useful.contains(w) && Math.abs(dist[u] + g.lengthM(e) - dist[w]) < 1e-6) {
                            useful.add(u);
                            if (!grid[e]) {
                                grid[e] = true;
                                why[e] = "a";
                            }
                        }
                    }
                }
            }
        }

        // (c) on every unit: biconnected blocks of gravel + backbone road (no connectors, no self-loops) with >= 2 edges
        // and >= floor of road + gravel make their vertices grid and their road edges grid
        cV = new boolean[n];
        AnalysisGraph.Builder mb = new AnalysisGraph.Builder();
        for (int e = 0; e < m; e++) {
            if (!(road[e] || gravel[e]) || g.nodeA(e) == g.nodeB(e)) continue;
            mb.addEdge(e, g.nodeA(e), g.nodeB(e), EdgeRole.TARGET, g.lengthM(e), e, null, null, 0, false);
        }
        AnalysisGraph mg = mb.build(n);
        BiconnectedDecomposition md = BiconnectedDecomposition.decompose(mg);
        int nb = Math.max(1, md.blockCount());
        int[] bCnt = new int[nb];
        double[] bLen = new double[nb];
        for (int i = 0; i < mg.edgeCount(); i++) {
            int bl = md.blockOf(i);
            if (bl < 0) continue;
            bCnt[bl]++;
            bLen[bl] += mg.lengthM(i);
        }
        for (int i = 0; i < mg.edgeCount(); i++) {
            int bl = md.blockOf(i);
            if (bl < 0 || bCnt[bl] < 2 || bLen[bl] < floorM) continue;
            int e = mg.ghEdgeId(i);
            cV[g.nodeA(e)] = cV[g.nodeB(e)] = true;
            if (road[e] && !grid[e]) {
                grid[e] = true;
                why[e] = "c";
            }
        }
        // guard: (a) adds grid only on units with no W55 grid
        for (int e = 0; e < m; e++)
            if ("a".equals(why[e]) && unitHasW55[unit.find(g.nodeA(e))])
                throw new IllegalStateException("grid guard: trunk edge " + e + " on a unit with W55 grid");

        gridV = new boolean[n];
        for (int e = 0; e < m; e++) if (grid[e]) gridV[g.nodeA(e)] = gridV[g.nodeB(e)] = true;
        for (int v = 0; v < n; v++) gridV[v] |= cV[v];
        unitRoot = new int[n];
        unitGridded = new boolean[n];
        for (int v = 0; v < n; v++) {
            unitRoot[v] = unit.find(v);
            if (gridV[v]) unitGridded[unitRoot[v]] = true;
        }
        return why;
    }

    /** Dijkstra over road edges from s, over the vertices {@code verts} of one road component; the farthest vertex. */
    private int roadDijkstra(int s, double[] dist, List<Integer> verts) {
        for (int v : verts) dist[v] = Double.POSITIVE_INFINITY;
        dist[s] = 0;
        PriorityQueue<double[]> q = new PriorityQueue<>(Comparator.comparingDouble(x -> x[0]));
        q.add(new double[]{0, s});
        int far = s;
        while (!q.isEmpty()) {
            double[] x = q.poll();
            int v = (int) x[1];
            if (x[0] > dist[v]) continue;
            if (dist[v] > dist[far] || (dist[v] == dist[far] && v < far)) far = v;
            for (int k = g.adjBegin(v); k < g.adjEnd(v); k++) {
                int e = g.adjEdge(k);
                if (!road[e]) continue;
                int u = g.other(e, v);
                double d = dist[v] + g.lengthM(e);
                if (d < dist[u]) {
                    dist[u] = d;
                    q.add(new double[]{d, u});
                }
            }
        }
        return far;
    }

    // --------------------------------------------------------------------------------------------- destinations

    private static final class Out {
        boolean[] kept, connOut, exitV, exitKeep;
        String[] mech;
        int[] pieceOfEdge;
        /** {id, edges, gravel, trail, exact, destination} per piece with gravel >= τ. */
        List<double[]> pieces;
    }

    /** Rule 4 (and 5) with the destinations in {@code sup} treated as ordinary pieces. */
    private Out candidate(Set<Integer> sup) {
        final int n = g.nodeCount(), m = g.edgeCount();
        boolean[] exitV = exitVertices();
        boolean[] kV = gridV.clone();
        for (int e = 0; e < m; e++) if (keptA[e]) kV[g.nodeA(e)] = kV[g.nodeB(e)] = true;

        boolean[] car = new boolean[m];
        AnalysisGraph.Builder b = new AnalysisGraph.Builder();
        for (int e = 0; e < m; e++) {
            car[e] = (road[e] && !grid[e]) || (gravel[e] && !keptA[e]) || conn[e];
            if (car[e]) b.addEdge(e, g.nodeA(e), g.nodeB(e), EdgeRole.TARGET, g.lengthM(e), e, null, null, 0, false);
        }
        AnalysisGraph cg = b.build(n);
        final int ms = cg.edgeCount();
        BiconnectedDecomposition d0 = BiconnectedDecomposition.decompose(cg);
        int[] bEdges = new int[Math.max(1, d0.blockCount())];
        for (int i = 0; i < ms; i++) if (d0.blockOf(i) >= 0) bEdges[d0.blockOf(i)]++;
        DisjointSet ds = new DisjointSet(n);
        boolean[] bridge = new boolean[ms];
        for (int i = 0; i < ms; i++) {
            boolean self = cg.nodeA(i) == cg.nodeB(i);
            bridge[i] = !self && d0.blockOf(i) >= 0 && bEdges[d0.blockOf(i)] == 1;
            if (!bridge[i]) ds.union(cg.nodeA(i), cg.nodeB(i));
        }
        Map<Integer, List<Integer>> pe = new LinkedHashMap<>();
        for (int i = 0; i < ms; i++)
            if (!bridge[i]) pe.computeIfAbsent(ds.find(cg.nodeA(i)), k -> new ArrayList<>()).add(i);
        int[] pieceOfEdge = new int[m];
        Arrays.fill(pieceOfEdge, -1);
        int[] pieceOfVertex = new int[n];
        Arrays.fill(pieceOfVertex, -1);
        List<double[]> pieces = new ArrayList<>();
        int np = pe.size();
        boolean[] core = new boolean[np];
        int pid = 0;
        for (List<Integer> l : pe.values()) {
            int[] a = new int[l.size()], bb = new int[l.size()];
            double[] w = new double[l.size()];
            double gm = 0;
            for (int k = 0; k < l.size(); k++) {
                int i = l.get(k), e = cg.ghEdgeId(i);
                a[k] = cg.nodeA(i);
                bb[k] = cg.nodeB(i);
                w[k] = gravel[e] ? g.lengthM(e) : 0;
                gm += w[k];
                pieceOfEdge[e] = pid;
                pieceOfVertex[a[k]] = pid;
                pieceOfVertex[bb[k]] = pid;
            }
            // rule 5: a destination needs every unit of its vertices to have grid
            boolean onGridless = false;
            for (int k = 0; k < l.size() && !onGridless; k++)
                onGridless = !unitGridded[unitRoot[a[k]]] || !unitGridded[unitRoot[bb[k]]];
            if (gm >= tau) {
                ClosedTrail.Res r = ClosedTrail.solve(a, bb, w, tau);
                core[pid] = r.m >= tau && !sup.contains(pid) && !onGridless;
                pieces.add(new double[]{pid, l.size(), gm, r.m, r.exact ? 1 : 0, core[pid] ? 1 : 0});
                if (r.m >= tau && !loop.containsKey(pid)) {
                    // the loop rule 4 divides by: the longest closed trail; solve(tau) stops at the first trail >= tau,
                    // so solve again without a cut; when that is not exact, the piece's gravel total (an upper bound)
                    ClosedTrail.Res x = ClosedTrail.solve(a, bb, w, Double.POSITIVE_INFINITY);
                    loop.put(pid, x.exact ? new double[]{Math.max(x.m, r.m), 1} : new double[]{gm, 0});
                }
            }
            pid++;
        }

        // block-cut tree of the carrier with grid / through vertices merged into ρ and each destination into one vertex
        final int rho = n;
        int nn = n + 1 + np;
        AnalysisGraph.Builder cb = new AnalysisGraph.Builder();
        for (int e = 0; e < m; e++) {
            if (!car[e]) continue;
            int a = rep(g.nodeA(e), kV, pieceOfVertex, core, rho), c = rep(g.nodeB(e), kV, pieceOfVertex, core, rho);
            if (a == c) continue;
            cb.addEdge(e, a, c, EdgeRole.TARGET, g.lengthM(e), e, null, null, 0, false);
        }
        AnalysisGraph sub = cb.build(nn);
        BlockCut bc = BlockCut.of(sub, nn, rho);
        final int nb = bc.nb, nt = bc.nt;
        int[] blockOfEdge = new int[m];
        Arrays.fill(blockOfEdge, -1);
        for (int i = 0; i < sub.edgeCount(); i++) if (bc.d.blockOf(i) >= 0) blockOfEdge[sub.ghEdgeId(i)] = bc.d.blockOf(i);
        boolean[] term = new boolean[nt];
        for (int v = rho; v < nn; v++) if (bc.cutId[v] >= 0) term[bc.cutId[v]] = true;
        int[] parent = new int[nt], comp = new int[nt], order = new int[nt];
        Arrays.fill(comp, -1);
        int no = 0, nc = 0;
        int[] stack = new int[nt];
        for (int r0 = 0; r0 < nt; r0++) {
            if (comp[r0] >= 0) continue;
            int sp = 0;
            stack[sp++] = r0;
            comp[r0] = nc;
            parent[r0] = -1;
            while (sp > 0) {
                int x = stack[--sp];
                order[no++] = x;
                for (int k = bc.st[x]; k < bc.st[x + 1]; k++) {
                    int y = bc.adj[k];
                    if (comp[y] >= 0) continue;
                    comp[y] = nc;
                    parent[y] = x;
                    stack[sp++] = y;
                }
            }
            nc++;
        }
        int[] cnt = new int[nt], total = new int[Math.max(1, nc)];
        for (int k = no - 1; k >= 0; k--) {
            int x = order[k];
            if (term[x]) cnt[x]++;
            if (parent[x] >= 0) cnt[parent[x]] += cnt[x];
            else total[comp[x]] = cnt[x];
        }
        boolean[] steiner = new boolean[nb];
        boolean[] compAnchored = new boolean[Math.max(1, nc)];
        if (bc.cutId[rho] >= 0) compAnchored[comp[bc.cutId[rho]]] = true;
        for (int bl = 0; bl < nb; bl++) {
            int dirs = total[comp[bl]] - cnt[bl] > 0 ? 1 : 0;
            for (int k = bc.st[bl]; k < bc.st[bl + 1]; k++)
                if (bc.adj[k] != parent[bl] && cnt[bc.adj[k]] > 0) dirs++;
            steiner[bl] = dirs >= 2;
        }

        // a destination's access to an exit (exits and ρ absorb), then the behind-the-cluster test
        boolean[] exitKeep = exitAccessSplit(car, kV, pieceOfVertex, core, rho, nn, exitV);
        boolean[] other = new boolean[m];
        for (int e = 0; e < m; e++)
            other[e] = car[e] && ((pieceOfEdge[e] >= 0 && core[pieceOfEdge[e]])
                    || (blockOfEdge[e] >= 0 && steiner[blockOfEdge[e]]));
        exitBehindDropped = new boolean[m];
        exitBehind(exitV, exitKeep, other, pieceOfEdge, pieceOfVertex, core);

        Out r = new Out();
        r.kept = new boolean[m];
        r.connOut = new boolean[m];
        r.mech = new String[m];
        r.pieceOfEdge = pieceOfEdge;
        r.pieces = pieces;
        r.exitV = exitV;
        r.exitKeep = new boolean[m];
        for (int e = 0; e < m; e++) {
            if (!car[e]) continue;
            boolean keep;
            if (pieceOfEdge[e] >= 0 && core[pieceOfEdge[e]]) {
                keep = true;
                r.mech[e] = "DEST";
            } else if (blockOfEdge[e] >= 0 && steiner[blockOfEdge[e]]) {
                keep = true;
                r.mech[e] = compAnchored[comp[blockOfEdge[e]]] ? "ACCESS" : "THROUGH";
            } else if (exitKeep[e]) {
                keep = true;
                r.mech[e] = "ACCESS";
                r.exitKeep[e] = true;
            } else {
                keep = false;
                r.mech[e] = "NO_TRAIL_OR_SIDE";
            }
            // rule 5: a segment all of whose units have no grid keeps nothing
            if (keep && !unitGridded[unitRoot[g.nodeA(e)]] && !unitGridded[unitRoot[g.nodeB(e)]]) {
                keep = false;
                r.mech[e] = "GRIDLESS";
            }
            if (keep && gravel[e]) r.kept[e] = true;
            if (keep && conn[e]) r.connOut[e] = true;
        }
        boolean[] caseAEdge = FilterPrimitives.keepBiconnectedToAnchor(g, activeA(), gridV);
        for (int e = 0; e < m; e++) if (conn[e] && caseAEdge[e]) r.connOut[e] = true;
        // a connector stays only in a component (over output connectors and kept gravel) that holds kept gravel
        DisjointSet cc = new DisjointSet(n);
        for (int e = 0; e < m; e++)
            if (r.connOut[e] || r.kept[e] || keptA[e]) cc.union(g.nodeA(e), g.nodeB(e));
        boolean[] has = new boolean[n];
        for (int e = 0; e < m; e++) if (r.kept[e] || keptA[e]) has[cc.find(g.nodeA(e))] = true;
        for (int e = 0; e < m; e++) if (r.connOut[e] && !has[cc.find(g.nodeA(e))]) r.connOut[e] = false;
        return r;
    }

    private boolean[] activeA() {
        boolean[] a = new boolean[g.edgeCount()];
        for (int e = 0; e < a.length; e++) a[e] = road[e] || gravel[e] || conn[e];
        return a;
    }

    private static int rep(int v, boolean[] kV, int[] pieceOfVertex, boolean[] core, int rho) {
        int p = pieceOfVertex[v];
        if (p >= 0 && core[p]) return rho + 1 + p;
        return kV[v] ? rho : v;
    }

    /** The block-cut tree of a contracted carrier: blocks 0..nb-1, then one node per cut vertex, ρ, destination or
     *  exit copy (vertex ids >= rho), as CSR adjacency. */
    private static final class BlockCut {
        BiconnectedDecomposition d;
        int nb, nt;
        int[] cutId, st, adj;

        static BlockCut of(AnalysisGraph sub, int nv, int rho) {
            BlockCut t = new BlockCut();
            final int ms = sub.edgeCount();
            t.d = BiconnectedDecomposition.decompose(sub);
            t.nb = Math.max(1, t.d.blockCount());
            long[] inc = new long[2 * ms];
            int ni = 0;
            for (int i = 0; i < ms; i++) {
                int bl = t.d.blockOf(i);
                if (bl < 0) continue;
                inc[ni++] = ((long) sub.nodeA(i) << 32) | bl;
                inc[ni++] = ((long) sub.nodeB(i) << 32) | bl;
            }
            inc = Arrays.copyOf(inc, ni);
            Arrays.sort(inc);
            int u0 = 0;
            for (int k = 0; k < inc.length; k++) if (k == 0 || inc[k] != inc[k - 1]) inc[u0++] = inc[k];
            inc = Arrays.copyOf(inc, u0);
            t.cutId = new int[nv];
            Arrays.fill(t.cutId, -1);
            int ncut = 0;
            for (int k = 0; k < inc.length; ) {
                int v = (int) (inc[k] >>> 32), k2 = k;
                while (k2 < inc.length && (int) (inc[k2] >>> 32) == v) k2++;
                if (k2 - k >= 2 || v >= rho) t.cutId[v] = t.nb + ncut++;
                k = k2;
            }
            t.nt = t.nb + ncut;
            t.st = new int[t.nt + 1];
            for (long x : inc) {
                int v = (int) (x >>> 32);
                if (t.cutId[v] < 0) continue;
                t.st[(int) (x & 0xffffffffL) + 1]++;
                t.st[t.cutId[v] + 1]++;
            }
            for (int k = 0; k < t.nt; k++) t.st[k + 1] += t.st[k];
            t.adj = new int[t.st[t.nt]];
            int[] cur = t.st.clone();
            for (long x : inc) {
                int v = (int) (x >>> 32);
                if (t.cutId[v] < 0) continue;
                int bl = (int) (x & 0xffffffffL);
                t.adj[cur[bl]++] = t.cutId[v];
                t.adj[cur[t.cutId[v]]++] = bl;
            }
            return t;
        }
    }

    // ------------------------------------------------------------------------------------------------------ exits

    /**
     * Exit vertices: both ends of a non-grid road edge whose road component holds >= access m of road on loops (road
     * edges in a road block of >= 2 edges, or a 1-edge self-loop).
     */
    private boolean[] exitVertices() {
        int n = g.nodeCount(), m = g.edgeCount();
        AnalysisGraph.Builder b = new AnalysisGraph.Builder();
        for (int e = 0; e < m; e++)
            if (road[e]) b.addEdge(e, g.nodeA(e), g.nodeB(e), EdgeRole.ANCHOR, g.lengthM(e), e, null, null, 0, false);
        AnalysisGraph rg = b.build(n);
        BiconnectedDecomposition d = BiconnectedDecomposition.decompose(rg);
        int[] be = new int[Math.max(1, d.blockCount())];
        for (int i = 0; i < rg.edgeCount(); i++) if (d.blockOf(i) >= 0) be[d.blockOf(i)]++;
        DisjointSet rc = new DisjointSet(n);
        for (int e = 0; e < m; e++) if (road[e]) rc.union(g.nodeA(e), g.nodeB(e));
        double[] cyc = new double[n];
        for (int i = 0; i < rg.edgeCount(); i++) {
            int bl = d.blockOf(i);
            boolean self = rg.nodeA(i) == rg.nodeB(i);
            if (self || (bl >= 0 && be[bl] >= 2)) cyc[rc.find(rg.nodeA(i))] += rg.lengthM(i);
        }
        boolean[] x = new boolean[n];
        for (int e = 0; e < m; e++) {
            if (!road[e] || grid[e] || cyc[rc.find(g.nodeA(e))] < accessM) continue;
            x[g.nodeA(e)] = x[g.nodeB(e)] = true;
        }
        return x;
    }

    /**
     * The exit-access pass on its own block-cut tree: the carrier contracted as in {@link #candidate}, then every exit
     * vertex split into one copy per incident carrier edge, so an exit never lies inside a block. A block is kept when a
     * destination lies in one of its directions and an exit in another; exits and ρ absorb (a search ends there).
     */
    private boolean[] exitAccessSplit(boolean[] car, boolean[] kV, int[] pieceOfVertex, boolean[] core, int rho,
                                      int nn, boolean[] exitV) {
        final int m = g.edgeCount();
        AnalysisGraph.Builder cb = new AnalysisGraph.Builder();
        int copies = 0;
        for (int e = 0; e < m; e++) {
            if (!car[e]) continue;
            int a = rep(g.nodeA(e), kV, pieceOfVertex, core, rho), c = rep(g.nodeB(e), kV, pieceOfVertex, core, rho);
            if (a == c) continue;
            if (a < rho && exitV[a]) a = nn + copies++;
            if (c < rho && exitV[c]) c = nn + copies++;
            cb.addEdge(e, a, c, EdgeRole.TARGET, g.lengthM(e), e, null, null, 0, false);
        }
        final int nv = nn + copies;
        AnalysisGraph sub = cb.build(nv);
        BlockCut bc = BlockCut.of(sub, nv, rho);
        final int nb = bc.nb, nt = bc.nt;
        boolean[] isC = new boolean[nt], isX = new boolean[nt], blk = new boolean[nt];
        for (int v = rho + 1; v < nn; v++) if (bc.cutId[v] >= 0) isC[bc.cutId[v]] = true;
        for (int v = nn; v < nv; v++) if (bc.cutId[v] >= 0) isX[bc.cutId[v]] = blk[bc.cutId[v]] = true;
        if (bc.cutId[rho] >= 0) blk[bc.cutId[rho]] = true;
        int[] parent = new int[nt], order = new int[nt];
        boolean[] seen = new boolean[nt];
        int no = 0;
        int[] stack = new int[nt];
        for (int r0 = 0; r0 < nt; r0++) {
            if (seen[r0]) continue;
            int sp = 0;
            stack[sp++] = r0;
            seen[r0] = true;
            parent[r0] = -1;
            while (sp > 0) {
                int x = stack[--sp];
                order[no++] = x;
                for (int k = bc.st[x]; k < bc.st[x + 1]; k++) {
                    int y = bc.adj[k];
                    if (seen[y]) continue;
                    seen[y] = true;
                    parent[y] = x;
                    stack[sp++] = y;
                }
            }
        }
        // sub*: from x's parent, going down into x's subtree, a destination / exit is reached without a blocker first
        boolean[] subC = new boolean[nt], subX = new boolean[nt];
        int[] kidC = new int[nt], kidX = new int[nt];
        for (int k = no - 1; k >= 0; k--) {
            int x = order[k];
            subC[x] = isC[x] || (!blk[x] && kidC[x] > 0);
            subX[x] = isX[x] || (!blk[x] && kidX[x] > 0);
            int p = parent[x];
            if (p >= 0) {
                if (subC[x]) kidC[p]++;
                if (subX[x]) kidX[p]++;
            }
        }
        // up*: from x, going up through its parent p, a destination / exit is reached without a blocker first
        boolean[] upC = new boolean[nt], upX = new boolean[nt];
        for (int k = 0; k < no; k++) {
            int x = order[k], p = parent[x];
            if (p < 0) continue;
            upC[x] = isC[p] || (!blk[p] && (upC[p] || kidC[p] - (subC[x] ? 1 : 0) > 0));
            upX[x] = isX[p] || (!blk[p] && (upX[p] || kidX[p] - (subX[x] ? 1 : 0) > 0));
        }
        boolean[] ok = new boolean[nb];
        for (int bl = 0; bl < nb; bl++) {
            List<boolean[]> dir = new ArrayList<>();
            if (parent[bl] >= 0) dir.add(new boolean[]{upC[bl], upX[bl]});
            for (int k = bc.st[bl]; k < bc.st[bl + 1]; k++) {
                int c = bc.adj[k];
                if (c != parent[bl]) dir.add(new boolean[]{subC[c], subX[c]});
            }
            for (int i = 0; i < dir.size() && !ok[bl]; i++)
                for (int j = 0; j < dir.size() && !ok[bl]; j++)
                    ok[bl] = i != j && dir.get(i)[0] && dir.get(j)[1];
        }
        boolean[] keep = new boolean[m];
        for (int i = 0; i < sub.edgeCount(); i++) {
            int bl = bc.d.blockOf(i);
            if (bl < 0) continue;
            keep[sub.ghEdgeId(i)] = ok[bl];
        }
        return keep;
    }

    /**
     * Exits behind the cluster are no exits (A86 item 3). Edges kept only by the exit pass are grouped (joined at
     * non-grid vertices). Per unit (destination K at a group vertex × exit road component Rc at a group vertex): Z =
     * the TC components (connected over TARGET + connectors) of K's piece; when Rc reaches no grid vertex in H (road,
     * TARGET, connectors) minus Z, no path from K to Rc is valid. Otherwise a TC component of the group outside Z is
     * critical when Rc no longer reaches the grid once it joins Z; the unit keeps the non-critical group edges that lie
     * in one group component with K and an exit of Rc. An edge is kept when some unit keeps it. Known limits (as b5):
     * components are tested one at a time; a component test, not a simple-path test; a group with no destination at
     * its own vertices gets one pseudo-unit seeded by the TC components at the group's vertices.
     */
    private void exitBehind(boolean[] exitV, boolean[] exitKeep, boolean[] other, int[] pieceOfEdge,
                            int[] pieceOfVertex, boolean[] core) {
        int n = g.nodeCount(), m = g.edgeCount();
        DisjointSet grp = new DisjointSet(n + m);
        List<Integer> only = new ArrayList<>();
        for (int e = 0; e < m; e++) {
            if (!exitKeep[e] || other[e]) continue;
            only.add(e);
            for (int v : new int[]{g.nodeA(e), g.nodeB(e)}) if (!gridV[v]) grp.union(n + e, v);
        }
        if (only.isEmpty()) return;
        DisjointSet tc = new DisjointSet(n);
        for (int e = 0; e < m; e++) if (gravel[e] || conn[e]) tc.union(g.nodeA(e), g.nodeB(e));
        DisjointSet rc = new DisjointSet(n);
        for (int e = 0; e < m; e++) if (road[e]) rc.union(g.nodeA(e), g.nodeB(e));
        Map<Integer, List<Integer>> groups = new TreeMap<>();
        for (int e : only) groups.computeIfAbsent(grp.find(n + e), k -> new ArrayList<>()).add(e);
        Map<Integer, List<Integer>> rcVerts = new HashMap<>();
        for (int v = 0; v < n; v++)
            for (int k = g.adjBegin(v); k < g.adjEnd(v); k++)
                if (road[g.adjEdge(k)]) {
                    rcVerts.computeIfAbsent(rc.find(v), x -> new ArrayList<>()).add(v);
                    break;
                }
        Map<Integer, Set<Integer>> zCore = new HashMap<>();
        for (int e = 0; e < m; e++)
            if ((gravel[e] || conn[e]) && pieceOfEdge[e] >= 0 && core[pieceOfEdge[e]])
                zCore.computeIfAbsent(pieceOfEdge[e], k -> new HashSet<>()).add(tc.find(g.nodeA(e)));
        for (List<Integer> ge : groups.values()) {
            Set<Integer> rcs = new TreeSet<>(), cores = new TreeSet<>(), gTc = new TreeSet<>(), adjTc = new HashSet<>();
            for (int e : ge) {
                if (gravel[e] || conn[e]) gTc.add(tc.find(g.nodeA(e)));
                for (int v : new int[]{g.nodeA(e), g.nodeB(e)}) {
                    if (exitV[v]) rcs.add(rc.find(v));
                    if (pieceOfVertex[v] >= 0 && core[pieceOfVertex[v]]) cores.add(pieceOfVertex[v]);
                    if (gridV[v]) continue;
                    for (int k = g.adjBegin(v); k < g.adjEnd(v); k++) {
                        int f = g.adjEdge(k);
                        if (gravel[f] || conn[f]) adjTc.add(tc.find(g.nodeA(f)));
                    }
                }
            }
            // its exit lies beyond a block kept for another reason: kept as the exit pass found it
            if (rcs.isEmpty()) continue;
            List<Integer> ks = new ArrayList<>(cores);
            if (ks.isEmpty()) ks.add(-1);
            Map<Integer, Integer> lid = new HashMap<>();
            for (int e : ge) {
                lid.putIfAbsent(g.nodeA(e), lid.size());
                lid.putIfAbsent(g.nodeB(e), lid.size());
            }
            boolean[] keepE = new boolean[ge.size()];
            for (int K : ks)
                for (int r0 : rcs) {
                    Set<Integer> zK = K < 0 ? adjTc : zCore.getOrDefault(K, Collections.emptySet());
                    Set<Integer> z = new HashSet<>(zK);
                    if (!escapes(tc, rcVerts.get(r0), z)) continue;
                    Set<Integer> critical = new HashSet<>();
                    for (int c : gTc) {
                        if (zK.contains(c)) continue;
                        z.add(c);
                        if (!escapes(tc, rcVerts.get(r0), z)) critical.add(c);
                        z.remove(c);
                    }
                    DisjointSet uf = new DisjointSet(lid.size());
                    boolean[] allowed = new boolean[ge.size()];
                    for (int i = 0; i < ge.size(); i++) {
                        int e = ge.get(i);
                        allowed[i] = !((gravel[e] || conn[e]) && critical.contains(tc.find(g.nodeA(e))));
                        if (allowed[i]) uf.union(lid.get(g.nodeA(e)), lid.get(g.nodeB(e)));
                    }
                    Set<Integer> hasCore = new HashSet<>(), hasExit = new HashSet<>();
                    for (int i = 0; i < ge.size(); i++) {
                        if (!allowed[i]) continue;
                        int e = ge.get(i);
                        for (int v : new int[]{g.nodeA(e), g.nodeB(e)}) {
                            int c = uf.find(lid.get(v));
                            if (exitV[v] && rc.find(v) == r0) hasExit.add(c);
                            if (K < 0 || pieceOfVertex[v] == K) hasCore.add(c);
                        }
                    }
                    for (int i = 0; i < ge.size(); i++) {
                        int c = uf.find(lid.get(g.nodeA(ge.get(i))));
                        if (allowed[i] && hasCore.contains(c) && hasExit.contains(c)) keepE[i] = true;
                    }
                }
            for (int i = 0; i < ge.size(); i++) {
                if (keepE[i]) continue;
                exitKeep[ge.get(i)] = false;
                exitBehindDropped[ge.get(i)] = true;
            }
        }
    }

    /** Does a road component (its vertices {@code start}) reach a grid vertex in H minus the TC components z? */
    private boolean escapes(DisjointSet tc, List<Integer> start, Set<Integer> z) {
        if (start == null) return false;
        BitSet seen = new BitSet(g.nodeCount());
        ArrayDeque<Integer> q = new ArrayDeque<>();
        for (int v : start)
            if (!seen.get(v)) {
                seen.set(v);
                q.add(v);
            }
        while (!q.isEmpty()) {
            int v = q.poll();
            if (gridV[v]) return true;
            for (int k = g.adjBegin(v); k < g.adjEnd(v); k++) {
                int f = g.adjEdge(k);
                if (!(road[f] || gravel[f] || conn[f])) continue;
                if ((gravel[f] || conn[f]) && z.contains(tc.find(g.nodeA(f)))) continue;
                int u = g.other(f, v);
                if (!seen.get(u)) {
                    seen.set(u);
                    q.add(u);
                }
            }
        }
        return false;
    }

    // --------------------------------------------------------------------------------------------- out-and-back

    /**
     * Per leaf destination in ρ's bridge tree: {piece, 0, loop, pendant, pendant gravel, road, connector, ratio, joins,
     * first edge, inner, loop exact}. ρ = grid vertices, (c) vertices and the ends of through gravel; a grid vertex is ρ
     * even inside a destination piece.
     */
    private List<double[]> pendant(Out o) {
        int n = g.nodeCount(), m = g.edgeCount();
        boolean[] kV = gridV.clone();
        for (int e = 0; e < m; e++) if (keptA[e]) kV[g.nodeA(e)] = kV[g.nodeB(e)] = true;
        boolean[] car = new boolean[m];
        for (int e = 0; e < m; e++) car[e] = (road[e] && !grid[e]) || (gravel[e] && !keptA[e]) || conn[e];
        Map<Integer, double[]> pinfo = new HashMap<>();
        for (double[] x : o.pieces) pinfo.put((int) x[0], x);
        int[] pieceOfVertex = new int[n];
        Arrays.fill(pieceOfVertex, -1);
        for (int e = 0; e < m; e++)
            if (o.pieceOfEdge[e] >= 0) pieceOfVertex[g.nodeA(e)] = pieceOfVertex[g.nodeB(e)] = o.pieceOfEdge[e];
        int rho = n;
        Map<Integer, Integer> destNode = new TreeMap<>();
        for (double[] x : o.pieces) if (x[5] == 1) destNode.put((int) x[0], n + 1 + destNode.size());
        int nn = n + 1 + destNode.size();
        int[] rep = new int[n];
        for (int v = 0; v < n; v++) {
            int pc = pieceOfVertex[v];
            if (kV[v]) rep[v] = rho;
            else rep[v] = pc >= 0 && destNode.containsKey(pc) ? destNode.get(pc) : v;
        }
        List<Integer> he = new ArrayList<>();
        int[] deg = new int[nn];
        for (int e = 0; e < m; e++) {
            if (!car[e]) continue;
            int a = rep[g.nodeA(e)], b = rep[g.nodeB(e)];
            if (a == b) continue;
            he.add(e);
            deg[a]++;
            deg[b]++;
        }
        int hm = he.size();
        int[] ha = new int[hm], hb = new int[hm];
        int[] st = new int[nn + 1];
        for (int v = 0; v < nn; v++) st[v + 1] = st[v] + deg[v];
        int[] adj = new int[2 * hm], cur = Arrays.copyOf(st, nn);
        for (int i = 0; i < hm; i++) {
            int e = he.get(i);
            ha[i] = rep[g.nodeA(e)];
            hb[i] = rep[g.nodeB(e)];
            adj[cur[ha[i]]++] = i;
            adj[cur[hb[i]]++] = i;
        }
        // bridges (iterative Tarjan over edge ids, so parallel edges are not bridges)
        int[] tin = new int[nn], low = new int[nn];
        Arrays.fill(tin, -1);
        boolean[] bridge = new boolean[hm];
        int timer = 0;
        int[] stv = new int[nn], ste = new int[nn], sti = new int[nn];
        for (int s = 0; s < nn; s++) {
            if (tin[s] >= 0 || st[s] == st[s + 1]) continue;
            int sp = 0;
            stv[sp] = s;
            ste[sp] = -1;
            sti[sp] = st[s];
            sp++;
            tin[s] = low[s] = timer++;
            while (sp > 0) {
                int v = stv[sp - 1];
                if (sti[sp - 1] < st[v + 1]) {
                    int i = adj[sti[sp - 1]++];
                    if (i == ste[sp - 1]) continue;
                    int u = ha[i] == v ? hb[i] : ha[i];
                    if (tin[u] < 0) {
                        tin[u] = low[u] = timer++;
                        stv[sp] = u;
                        ste[sp] = i;
                        sti[sp] = st[u];
                        sp++;
                    } else low[v] = Math.min(low[v], tin[u]);
                } else {
                    sp--;
                    if (sp > 0) {
                        int pv = stv[sp - 1];
                        low[pv] = Math.min(low[pv], low[v]);
                        if (low[v] > tin[pv]) bridge[ste[sp]] = true;
                    }
                }
            }
        }
        DisjointSet cls = new DisjointSet(nn);
        for (int i = 0; i < hm; i++) if (!bridge[i]) cls.union(ha[i], hb[i]);
        Map<Integer, List<int[]>> tadj = new HashMap<>();
        for (int i = 0; i < hm; i++)
            if (bridge[i]) {
                int ca = cls.find(ha[i]), cb = cls.find(hb[i]);
                tadj.computeIfAbsent(ca, k -> new ArrayList<>()).add(new int[]{cb, i});
                tadj.computeIfAbsent(cb, k -> new ArrayList<>()).add(new int[]{ca, i});
            }
        Map<Integer, Integer> termIn = new HashMap<>();
        int rhoCls = cls.find(rho);
        boolean rhoUsed = st[rho] < st[rho + 1];
        if (rhoUsed) termIn.merge(rhoCls, 1, Integer::sum);
        for (int dn : destNode.values()) termIn.merge(cls.find(dn), 1, Integer::sum);
        Map<Integer, Integer> parent = new HashMap<>(), rootOf = new HashMap<>();
        List<Integer> order = new ArrayList<>();
        List<Integer> roots = new ArrayList<>();
        if (rhoUsed) roots.add(rhoCls);
        for (int dn : destNode.values()) roots.add(cls.find(dn));
        for (int r0 : roots) {
            if (parent.containsKey(r0)) continue;
            ArrayDeque<Integer> q = new ArrayDeque<>();
            q.add(r0);
            parent.put(r0, -1);
            rootOf.put(r0, r0);
            while (!q.isEmpty()) {
                int c = q.poll();
                order.add(c);
                for (int[] x : tadj.getOrDefault(c, Collections.emptyList())) {
                    if (parent.containsKey(x[0])) continue;
                    parent.put(x[0], c);
                    rootOf.put(x[0], r0);
                    q.add(x[0]);
                }
            }
        }
        Map<Integer, Integer> sub = new HashMap<>();
        for (int k = order.size() - 1; k >= 0; k--) {
            int c = order.get(k);
            sub.merge(c, termIn.getOrDefault(c, 0), Integer::sum);
            int pc = parent.get(c);
            if (pc >= 0) sub.merge(pc, sub.get(c), Integer::sum);
        }
        int[] firstEdge = new int[nn];
        Arrays.fill(firstEdge, -1);
        for (int e = 0; e < m; e++)
            if (o.pieceOfEdge[e] >= 0 && destNode.containsKey(o.pieceOfEdge[e]) && gravel[e]) {
                int dn = destNode.get(o.pieceOfEdge[e]);
                if (firstEdge[dn] < 0) firstEdge[dn] = e;
            }
        List<double[]> res = new ArrayList<>();
        for (Map.Entry<Integer, Integer> en : destNode.entrySet()) {
            int dn = en.getValue(), c = cls.find(dn);
            if (termIn.getOrDefault(c, 0) != 1) continue;                                // another anchor in its piece
            if (!rhoUsed || !Integer.valueOf(rhoCls).equals(rootOf.get(c))) continue;     // no fixed anchor in its tree
            int[] dir = null;
            int ndir = 0;
            for (int[] x : tadj.getOrDefault(c, Collections.emptyList()))
                if (beyond(c, x, parent, sub, rootOf) > 0) {
                    ndir++;
                    dir = x;
                }
            if (ndir != 1) continue;                                                      // not an end loop
            double pm = 0, pg = 0, pr = 0, pcn = 0, inner = 0;
            int joins, b = dir[1], at = dir[0];
            while (true) {
                int e = he.get(b);
                double len = g.lengthM(e);
                pm += len;
                if (gravel[e]) pg += len;
                else if (conn[e]) pcn += len;
                else pr += len;
                if (termIn.getOrDefault(at, 0) > 0) {
                    joins = at == rhoCls && rhoUsed ? 0 : 1;
                    break;
                }
                int[] next = null;
                int cnt = 0;
                for (int[] x : tadj.getOrDefault(at, Collections.emptyList())) {
                    if (x[1] == b) continue;
                    if (beyond(at, x, parent, sub, rootOf) > 0) {
                        cnt++;
                        next = x;
                    }
                }
                if (cnt != 1) {
                    joins = 2;
                    break;
                }
                int entry = cls.find(ha[b]) == at ? ha[b] : hb[b];
                int exit = cls.find(ha[next[1]]) == at ? ha[next[1]] : hb[next[1]];
                double d = innerRoute(entry, exit, at, st, adj, ha, hb, bridge, he);
                inner += d;
                pm += d;
                b = next[1];
                at = next[0];
            }
            double[] lp = loop.get(en.getKey());
            double trail = lp[0], exactLoop = lp[1];
            res.add(new double[]{en.getKey(), 0, trail, pm, pg, pr, pcn, pm / trail, joins, firstEdge[dn], inner,
                    exactLoop});
        }
        return res;
    }

    /** Anchors on the far side of tree edge x = {other class, bridge} seen from class c. */
    private static int beyond(int c, int[] x, Map<Integer, Integer> parent, Map<Integer, Integer> sub,
                              Map<Integer, Integer> rootOf) {
        if (!parent.containsKey(c)) return 0;
        int y = x[0];
        if (parent.get(y) != null && parent.get(y) == c) return sub.get(y);   // y is c's child
        return sub.get(rootOf.get(c)) - sub.get(c);                          // y is c's parent
    }

    /** Shortest route between two vertices of one 2-edge-connected class over its non-bridge edges. */
    private double innerRoute(int s, int t, int c, int[] st, int[] adj, int[] ha, int[] hb, boolean[] bridge,
                              List<Integer> he) {
        if (s == t) return 0;
        Map<Integer, Double> dist = new HashMap<>();
        PriorityQueue<double[]> pq = new PriorityQueue<>(Comparator.comparingDouble(x -> x[0]));
        dist.put(s, 0.0);
        pq.add(new double[]{0, s});
        while (!pq.isEmpty()) {
            double[] x = pq.poll();
            int v = (int) x[1];
            if (x[0] > dist.get(v)) continue;
            if (v == t) return x[0];
            for (int k = st[v]; k < st[v + 1]; k++) {
                int i = adj[k];
                if (bridge[i]) continue;
                int u = ha[i] == v ? hb[i] : ha[i];
                double d = x[0] + g.lengthM(he.get(i));
                if (d < dist.getOrDefault(u, Double.POSITIVE_INFINITY)) {
                    dist.put(u, d);
                    pq.add(new double[]{d, u});
                }
            }
        }
        throw new IllegalStateException("no inner route in class " + c);
    }
}
