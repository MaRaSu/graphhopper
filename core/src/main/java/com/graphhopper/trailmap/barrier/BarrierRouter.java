package com.graphhopper.trailmap.barrier;

import com.carrotsearch.hppc.IntArrayList;
import com.graphhopper.GHRequest;
import com.graphhopper.GHResponse;
import com.graphhopper.ResponsePath;
import com.graphhopper.config.Profile;
import com.graphhopper.routing.*;
import com.graphhopper.routing.ev.BooleanEncodedValue;
import com.graphhopper.routing.ev.EncodedValueLookup;
import com.graphhopper.routing.ev.EnumEncodedValue;
import com.graphhopper.routing.ev.Subnetwork;
import com.graphhopper.routing.lm.LandmarkStorage;
import com.graphhopper.routing.querygraph.QueryGraph;
import com.graphhopper.routing.querygraph.VirtualEdgeIteratorState;
import com.graphhopper.trailmap.personal.RecreateVias;
import com.graphhopper.routing.util.DefaultSnapFilter;
import com.graphhopper.routing.util.DirectedEdgeFilter;
import com.graphhopper.routing.util.EdgeFilter;
import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.routing.weighting.Weighting;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.storage.NodeAccess;
import com.graphhopper.storage.RoutingCHGraph;
import com.graphhopper.storage.index.LocationIndex;
import com.graphhopper.storage.index.Snap;
import com.graphhopper.util.*;
import com.graphhopper.util.details.PathDetailsBuilderFactory;
import com.graphhopper.util.exceptions.ConnectionNotFoundException;
import com.graphhopper.util.shapes.GHPoint;

import java.util.*;

import static com.graphhopper.util.DistanceCalcEarth.DIST_EARTH;
import static com.graphhopper.util.Parameters.Algorithms.ALT_ROUTE;
import static com.graphhopper.util.Parameters.Algorithms.ROUND_TRIP;

/**
 * /route with {@code "barriers": "v1"} (docs/gh_barrier_gate_implementation.md §1.2–1.8). Without that hint every call
 * goes to the stock {@link Router} unchanged. With it:
 * <ol>
 * <li>route points snap on {@code <profile>_subnetwork_b}, so a point behind a barrier stays where it is;</li>
 * <li>a heading snap that would land on the other side of a closed barrier than the plain snap is dropped;</li>
 * <li>when no connection exists, the request is searched again with ASK barriers open at
 * {@link BarrierPassWeighting#CROSSING_WEIGHT}; the path is returned with its crossings (W1 / W2, 12.5 m either side,
 * 25 m shared when one side is short) in {@code hints.barriers}. If that fails too and a route exists through a REFUSE barrier, the answer is a
 * {@link BarrierRefusedException} naming the barrier;</li>
 * <li>every path through a NOTICE barrier (opening hours) lists it in {@code hints.barriers.paths[i].notices}.</li>
 * </ol>
 * An ASK barrier with an allowed way round is never crossed: the first search succeeds and goes round.
 */
public class BarrierRouter extends Router {

    public static final String HINT = "barriers";
    public static final String VERSION = "v1";
    /** internal: which barrier classes the solver opens (none | ask | ask_refuse) */
    static final String PASS_HINT = "barriers.internal_pass";
    static final double HALF_CROSSING_M = 12.5, GROUP_M = 25, JUNCTION_GAP_M = 2, NOTICE_M = 1.0;
    /** W35: the least distance of W1 / W2 from their barrier (owner's lever, A55; proposed 1 m). */
    static final double MIN_W_M = 1.0;
    /** W37: the W1–W2 distance along the path the two sides share (owner: 25 m, so the two waypoints show apart). */
    static final double CROSSING_M = 2 * HALF_CROSSING_M;
    /**
     * W37 step 2: an even pair whose W1 or W2 sits past a junction is used only if the path between them stays within
     * this many metres of the straight W1–W2 line ("on a straight road I expect a even pair", owner A56; value: A58).
     */
    static final double EVEN_MAX_CORNER_M = 3;
    /** internal: marks the app's re-create pieces the server routes itself for the even-pair check (no check inside) */
    static final String PIECE_HINT = "barriers.internal_piece";
    static final double HEADING_GUARD_M = 50;

    private final BarrierTable table;
    private final Map<Long, List<BarrierTable.Row>> noticeCells;

    public BarrierRouter(BaseGraph graph, EncodingManager encodingManager, LocationIndex locationIndex,
                         Map<String, Profile> profilesByName, PathDetailsBuilderFactory pathDetailsBuilderFactory,
                         TranslationMap translationMap, RouterConfig routerConfig, WeightingFactory weightingFactory,
                         Map<String, RoutingCHGraph> chGraphs, Map<String, LandmarkStorage> landmarks, BarrierTable table) {
        super(graph, encodingManager, locationIndex, profilesByName, pathDetailsBuilderFactory, translationMap,
                routerConfig, weightingFactory, chGraphs, landmarks);
        this.table = table;
        this.noticeCells = table.noticeCells(); // built once per table, shared by every router
    }

    public static boolean isOn(GHRequest request) {
        return VERSION.equals(request.getHints().getString(HINT, ""));
    }

    // ---------------------------------------------------------------------------------------------- entry point

    @Override
    public GHResponse route(GHRequest request) {
        if (!isOn(request))
            return super.route(request);
        request.getHints().putObject(PASS_HINT, "none");
        GHResponse first;
        try {
            first = super.route(request);
        } finally {
            request.getHints().remove(PASS_HINT);
        }
        if (!isConnectionNotFound(first) || ROUND_TRIP.equalsIgnoreCase(request.getAlgorithm())) {
            addNotices(request, first);
            return first;
        }
        GHResponse crossed = routeWithPass(request, "ask");
        if (!crossed.hasErrors()) {
            addNotices(request, crossed);
            return crossed;
        }
        GHResponse refused = routeWithPass(request, "ask_refuse");
        if (!refused.hasErrors()) {
            @SuppressWarnings("unchecked")
            Map<String, Object> refusal = (Map<String, Object>) refused.getHints().getObject("barriers.refusal", null);
            if (refusal != null) {
                GHResponse rsp = new GHResponse();
                rsp.addError(new BarrierRefusedException((String) refusal.remove("message"), refusal));
                return rsp;
            }
        }
        addNotices(request, first);
        return first;
    }

    private GHResponse routeWithPass(GHRequest request, String pass) {
        String algorithm = request.getAlgorithm();
        request.getHints().putObject(PASS_HINT, pass);
        // a crossing goes on the main path only: alternatives are not searched through barriers
        if (ALT_ROUTE.equalsIgnoreCase(algorithm))
            request.setAlgorithm("");
        try {
            return super.route(request);
        } finally {
            request.getHints().remove(PASS_HINT);
            request.setAlgorithm(algorithm);
        }
    }

    private static boolean isConnectionNotFound(GHResponse rsp) {
        if (!rsp.hasErrors())
            return false;
        for (Throwable t : rsp.getErrors())
            if (!(t instanceof ConnectionNotFoundException))
                return false;
        return true;
    }

    // ---------------------------------------------------------------------------------------------- solver

    @Override
    protected Solver createFlexSolver(GHRequest request, Map<String, Profile> profilesByName, RouterConfig routerConfig,
                                      EncodingManager encodingManager, WeightingFactory weightingFactory, BaseGraph baseGraph,
                                      LocationIndex locationIndex) {
        if (!isOn(request))
            return super.createFlexSolver(request, profilesByName, routerConfig, encodingManager, weightingFactory, baseGraph, locationIndex);
        return new BarrierFlexSolver(request, profilesByName, routerConfig, encodingManager, weightingFactory, baseGraph,
                locationIndex, request.getHints().getString(PASS_HINT, "none"));
    }

    /** Which barrier classes this request's solver opens (none | ask | ask_refuse); for subclasses' own solvers. */
    protected static String passOf(GHRequest request) {
        return request.getHints().getString(PASS_HINT, "none");
    }

    /** The flagged solver. Public so a router subclass can extend it (its routeVia needs this type for the crossings). */
    public static class BarrierFlexSolver extends FlexSolver {
        private final String pass;
        Weighting base;
        EnumEncodedValue<BarrierClass> barrierEnc;

        protected BarrierFlexSolver(GHRequest request, Map<String, Profile> profilesByName, RouterConfig routerConfig,
                          EncodedValueLookup lookup, WeightingFactory weightingFactory, BaseGraph graph,
                          LocationIndex locationIndex, String pass) {
            super(request, profilesByName, routerConfig, lookup, weightingFactory, graph, locationIndex);
            this.pass = pass;
        }

        @Override
        protected Weighting createWeighting() {
            base = super.createWeighting();
            barrierEnc = BarrierProfiles.barrierEnc(lookup, profile);
            if (barrierEnc == null || "none".equals(pass))
                return base;
            EnumSet<BarrierClass> open = "ask".equals(pass) ? EnumSet.of(BarrierClass.ASK)
                    : EnumSet.of(BarrierClass.ASK, BarrierClass.REFUSE);
            return new BarrierPassWeighting(base, barrierEnc, open, BarrierPassWeighting.CROSSING_WEIGHT);
        }

        @Override
        protected EdgeFilter createSnapFilter() {
            return new DefaultSnapFilter(base, BarrierProfiles.subnetworkEnc(lookup, profile.getName()));
        }

        @Override
        protected DirectedEdgeFilter createDirectedEdgeFilter() {
            BooleanEncodedValue sub = BarrierProfiles.subnetworkEnc(lookup, profile.getName());
            return (edge, reverse) -> !edge.get(sub) && Double.isFinite(base.calcEdgeWeight(edge, reverse));
        }

        EdgeFilter snapFilter() {
            return createSnapFilter();
        }

        DirectedEdgeFilter directedFilter() {
            return createDirectedEdgeFilter();
        }

        PathCalculator pathCalculator(QueryGraph queryGraph) {
            return createPathCalculator(queryGraph);
        }

        Weighting weighting() {
            return weighting;
        }

        String modeName() {
            return barrierEnc != null && BarrierClass.KEY_FOOT.equals(barrierEnc.getName()) ? "foot" : "bike";
        }

        /** The import's island marking with barriers closed ({@code <profile>_subnetwork}), or null. */
        BooleanEncodedValue islandEnc() {
            String key = Subnetwork.key(profile.getName());
            return lookup.hasEncodedValue(key) ? lookup.getBooleanEncodedValue(key) : null;
        }

        Set<BarrierClass> crossable() {
            if ("ask".equals(pass))
                return EnumSet.of(BarrierClass.ASK);
            if ("ask_refuse".equals(pass))
                return EnumSet.of(BarrierClass.ASK, BarrierClass.REFUSE);
            return EnumSet.noneOf(BarrierClass.class);
        }
    }

    // ---------------------------------------------------------------------------------------------- via routing

    @Override
    protected GHResponse routeAlt(GHRequest request, Solver solver) {
        // flag only: the same heading-snap guard as routeVia (§1.5), then alternatives as today with the guarded headings
        if (!(solver instanceof BarrierFlexSolver) || request.getHeadings().isEmpty())
            return super.routeAlt(request, solver);
        BarrierFlexSolver bs = (BarrierFlexSolver) solver;
        List<Double> original = request.getHeadings();
        List<Double> headings = new ArrayList<>(original);
        EdgeFilter snapFilter = bs.snapFilter();
        DirectedEdgeFilter directedEdgeFilter = bs.directedFilter();
        List<Snap> snaps = ViaRouting.lookup(encodingManager, request.getPoints(), snapFilter, locationIndex,
                request.getSnapPreventions(), request.getPointHints(), directedEdgeFilter, headings);
        guardHeadingSnaps(request, snapFilter, directedEdgeFilter, snaps, headings, bs.base, bs.barrierEnc);
        if (headings.equals(original))
            return super.routeAlt(request, solver);
        request.setHeadings(headings);
        try {
            return super.routeAlt(request, solver);
        } finally {
            request.setHeadings(original);
        }
    }

    @Override
    protected GHResponse routeVia(GHRequest request, Solver solver) {
        if (!(solver instanceof BarrierFlexSolver))
            return super.routeVia(request, solver);
        BarrierFlexSolver bs = (BarrierFlexSolver) solver;
        GHResponse ghRsp = new GHResponse();
        StopWatch sw = new StopWatch().start();
        DirectedEdgeFilter directedEdgeFilter = bs.directedFilter();
        EdgeFilter snapFilter = bs.snapFilter();
        List<Double> headings = new ArrayList<>(request.getHeadings());
        List<Snap> snaps = ViaRouting.lookup(encodingManager, request.getPoints(), snapFilter, locationIndex,
                request.getSnapPreventions(), request.getPointHints(), directedEdgeFilter, headings);
        guardHeadingSnaps(request, snapFilter, directedEdgeFilter, snaps, headings, bs.base, bs.barrierEnc);
        ghRsp.addDebugInfo("idLookup:" + sw.stop().getSeconds() + "s");
        QueryGraph queryGraph = QueryGraph.create(graph, snaps);
        PathCalculator pathCalculator = bs.pathCalculator(queryGraph);
        boolean passThrough = request.getHints().getBool(Parameters.Routing.PASS_THROUGH, false);
        String curbsideStrictness = request.getHints().has(Parameters.Routing.CURBSIDE_STRICTNESS)
                ? request.getHints().getString(Parameters.Routing.CURBSIDE_STRICTNESS, "strict")
                : (request.getHints().getBool("force_curbside", true) ? "strict" : "soft");
        ViaRouting.Result result = ViaRouting.calcPaths(request.getPoints(), queryGraph, snaps, directedEdgeFilter,
                pathCalculator, request.getCurbsides(), curbsideStrictness, headings, passThrough);
        if (request.getPoints().size() != result.paths.size() + 1)
            throw new RuntimeException("There should be exactly one more point than paths. points:" + request.getPoints().size() + ", paths:" + result.paths.size());

        PointList waypoints = new PointList(snaps.size(), graph.getNodeAccess().is3D());
        for (Snap snap : snaps)
            waypoints.add(snap.getSnappedPoint());
        ResponsePath responsePath = createPathMerger(request, bs.weighting(), queryGraph, headings)
                .doWork(waypoints, result.paths, encodingManager, translationMap.getWithFallBack(request.getLocale()));
        responsePath.addDebugInfo(result.debug);
        ghRsp.add(responsePath);
        ghRsp.getHints().putObject("visited_nodes.sum", result.visitedNodes);
        ghRsp.getHints().putObject("visited_nodes.average", (float) result.visitedNodes / (snaps.size() - 1));

        Set<BarrierClass> crossable = bs.crossable();
        if (!crossable.isEmpty() && bs.barrierEnc != null && !responsePath.hasErrors()) {
            String mode = bs.modeName();
            List<Map<String, Object>> crossings = new ArrayList<>();
            Map<String, Object> refusal = null;
            for (int leg = 0; leg < result.paths.size(); leg++) {
                for (Map<String, Object> c : crossingsOfLeg(request, result.paths.get(leg), queryGraph, bs.barrierEnc,
                        crossable, mode, leg)) {
                    if ("refuse".equals(c.get("class"))) {
                        if (refusal == null)
                            refusal = refusalOf(c, leg, startIsBehind(snaps, leg, bs.islandEnc()));
                    } else {
                        crossings.add(c);
                    }
                }
            }
            addPointIndexes(crossings, result.paths, responsePath.getPoints());
            if (refusal != null) {
                ghRsp.getHints().putObject("barriers.refusal", refusal);
            } else {
                ghRsp.getHints().putObject("barriers.crossings", crossings);
            }
        }
        return ghRsp;
    }

    private static final String W1_M = "_w1_m", W2_M = "_w2_m";

    /**
     * {@code w1_index} / {@code w2_index}: the index of the last point of the response's {@code points} at or before
     * W1 (W2), so a client can cut the path at W1 and W2 without searching. Measured along the response polyline;
     * the legs' metres are offset by the lengths of the legs before.
     */
    private static void addPointIndexes(List<Map<String, Object>> crossings, List<Path> legs, PointList pts) {
        double[] cum = new double[pts.size()];
        for (int i = 1; i < pts.size(); i++)
            cum[i] = cum[i - 1] + DIST_EARTH.calcDist(pts.getLat(i - 1), pts.getLon(i - 1), pts.getLat(i), pts.getLon(i));
        for (Map<String, Object> c : crossings) {
            int leg = (Integer) c.get("leg");
            double offset = 0;
            for (int k = 0; k < leg; k++)
                offset += legs.get(k).getDistance();
            c.put("w1_index", indexAtOrBefore(cum, offset + (Double) c.remove(W1_M)));
            c.put("w2_index", indexAtOrBefore(cum, offset + (Double) c.remove(W2_M)));
        }
    }

    private static int indexAtOrBefore(double[] cum, double s) {
        int i = 0;
        while (i + 1 < cum.length && cum[i + 1] <= s + 1e-6)
            i++;
        return i;
    }

    private PathMerger createPathMerger(GHRequest request, Weighting weighting, QueryGraph queryGraph, List<Double> headings) {
        boolean enableInstructions = request.getHints().getBool(Parameters.Routing.INSTRUCTIONS, routerConfig.isInstructionsEnabled());
        boolean calcPoints = request.getHints().getBool(Parameters.Routing.CALC_POINTS, routerConfig.isCalcPoints());
        double wayPointMaxDistance = request.getHints().getDouble(Parameters.Routing.WAY_POINT_MAX_DISTANCE, 0.5);
        double elevationWayPointMaxDistance = request.getHints().getDouble(Parameters.Routing.ELEVATION_WAY_POINT_MAX_DISTANCE, routerConfig.getElevationWayPointMaxDistance());
        RamerDouglasPeucker peucker = new RamerDouglasPeucker().
                setMaxDistance(wayPointMaxDistance).
                setElevationMaxDistance(elevationWayPointMaxDistance);
        PathMerger pathMerger = new PathMerger(queryGraph, weighting).
                setCalcPoints(calcPoints).
                setRamerDouglasPeucker(peucker).
                setEnableInstructions(enableInstructions).
                setPathDetailsBuilders(pathDetailsBuilderFactory, request.getPathDetails()).
                setSimplifyResponse(routerConfig.isSimplifyResponse() && wayPointMaxDistance > 0);
        if (!headings.isEmpty())
            pathMerger.setFavoredHeading(headings.get(0));
        return pathMerger;
    }

    /**
     * GraphHopper's heading snap (edges within 20 m whose bearing matches) can put a point on the far side of a closed
     * barrier, e.g. W2 12.5 m behind a gate onto the road in front. For each point with a heading: if the heading
     * snap and the plain snap differ, the plain snap's edge can't be reached from the heading snap's edge within
     * {@value #HEADING_GUARD_M} m over open edges and that search met a closed barrier edge, the plain snap is used
     * and that point's heading is dropped.
     */
    private void guardHeadingSnaps(GHRequest request, EdgeFilter snapFilter, DirectedEdgeFilter directedEdgeFilter,
                                   List<Snap> snaps, List<Double> headings, Weighting base, EnumEncodedValue<BarrierClass> enc) {
        if (headings.isEmpty())
            return;
        boolean any = false;
        for (Double h : headings)
            any |= h != null && !Double.isNaN(h);
        if (!any)
            return;
        List<Snap> plain = ViaRouting.lookup(encodingManager, request.getPoints(), snapFilter, locationIndex,
                request.getSnapPreventions(), request.getPointHints(), directedEdgeFilter, Collections.emptyList());
        boolean single = headings.size() == 1;
        for (int i = 0; i < snaps.size(); i++) {
            Double h = single ? (i == 0 ? headings.get(0) : null) : headings.get(i);
            if (h == null || Double.isNaN(h))
                continue;
            Snap a = snaps.get(i), b = plain.get(i);
            if (a.getClosestEdge().getEdge() == b.getClosestEdge().getEdge())
                continue;
            if (enc != null && separatedByBarrier(a.getClosestEdge(), b.getClosestEdge(), base, enc, HEADING_GUARD_M)) {
                snaps.set(i, b);
                if (single)
                    headings.set(0, Double.NaN);
                else
                    headings.set(i, Double.NaN);
            }
        }
    }

    /**
     * True when the two edges are not connected within maxM over open edges AND that search met a closed ASK/REFUSE
     * barrier edge, i.e. the heading snap is on the other side of a barrier. Two edges that are merely far apart (a
     * bridge over a road, a parallel road with a distant junction) are not separated by a barrier.
     */
    private boolean separatedByBarrier(EdgeIteratorState from, EdgeIteratorState to, Weighting base,
                                       EnumEncodedValue<BarrierClass> enc, double maxM) {
        Set<Integer> target = new HashSet<>(Arrays.asList(to.getBaseNode(), to.getAdjNode()));
        Map<Integer, Double> dist = new HashMap<>();
        PriorityQueue<double[]> q = new PriorityQueue<>(Comparator.comparingDouble(x -> x[0]));
        for (int n : new int[]{from.getBaseNode(), from.getAdjNode()}) {
            dist.put(n, 0.0);
            q.add(new double[]{0, n});
        }
        boolean metBarrier = false;
        EdgeExplorer explorer = graph.createEdgeExplorer();
        while (!q.isEmpty()) {
            double[] cur = q.poll();
            int n = (int) cur[1];
            if (target.contains(n))
                return false;
            if (cur[0] > maxM || cur[0] > dist.getOrDefault(n, Double.MAX_VALUE))
                continue;
            EdgeIterator it = explorer.setBaseNode(n);
            while (it.next()) {
                if (!Double.isFinite(base.calcEdgeWeight(it, false)) && !Double.isFinite(base.calcEdgeWeight(it, true))) {
                    metBarrier |= it.get(enc).closes();
                    continue;
                }
                double nd = cur[0] + it.getDistance();
                if (nd <= maxM && nd < dist.getOrDefault(it.getAdjNode(), Double.MAX_VALUE)) {
                    dist.put(it.getAdjNode(), nd);
                    q.add(new double[]{nd, it.getAdjNode()});
                }
            }
        }
        return metBarrier;
    }

    // ---------------------------------------------------------------------------------------------- crossings

    /** One leg's geometry with cumulative metres, the barrier edges on it and the junction positions. */
    private static final class Leg {
        final List<double[]> pts = new ArrayList<>(); // lat, lon, cumulative m
        final List<Double> junctions = new ArrayList<>();
        final List<double[]> barriers = new ArrayList<>(); // position m, edge index in edges
        final List<Double> edgeEnd = new ArrayList<>(); // cumulative m at the end of each edge
        final List<EdgeIteratorState> edges;
        double length;

        Leg(List<EdgeIteratorState> edges) {
            this.edges = edges;
        }

        GHPoint at(double s) {
            s = Math.max(0, Math.min(length, s));
            for (int i = 1; i < pts.size(); i++) {
                double[] a = pts.get(i - 1), b = pts.get(i);
                if (b[2] >= s) {
                    double seg = b[2] - a[2];
                    double f = seg <= 0 ? 0 : (s - a[2]) / seg;
                    return new GHPoint(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]));
                }
            }
            double[] last = pts.get(pts.size() - 1);
            return new GHPoint(last[0], last[1]);
        }
    }

    private Leg legOf(Path path, QueryGraph queryGraph, EnumEncodedValue<BarrierClass> enc, Set<BarrierClass> crossable) {
        Leg leg = new Leg(path.calcEdges());
        int baseNodes = graph.getNodes();
        EdgeExplorer explorer = graph.createEdgeExplorer();
        double s = 0;
        for (int e = 0; e < leg.edges.size(); e++) {
            EdgeIteratorState edge = leg.edges.get(e);
            PointList pl = edge.fetchWayGeometry(FetchMode.ALL);
            if (leg.pts.isEmpty())
                leg.pts.add(new double[]{pl.getLat(0), pl.getLon(0), 0});
            if (crossable.contains(edge.get(enc)))
                leg.barriers.add(new double[]{s, e});
            for (int i = 1; i < pl.size(); i++) {
                s += DIST_EARTH.calcDist(pl.getLat(i - 1), pl.getLon(i - 1), pl.getLat(i), pl.getLon(i));
                leg.pts.add(new double[]{pl.getLat(i), pl.getLon(i), s});
            }
            leg.edgeEnd.add(s);
            int adj = edge.getAdjNode();
            if (e < leg.edges.size() - 1 && adj < baseNodes && degree(explorer, adj) >= 3)
                leg.junctions.add(s);
        }
        leg.length = s;
        return leg;
    }

    private static int degree(EdgeExplorer explorer, int node) {
        int d = 0;
        EdgeIterator it = explorer.setBaseNode(node);
        while (it.next())
            d++;
        return d;
    }

    private List<Map<String, Object>> crossingsOfLeg(GHRequest request, Path path, QueryGraph queryGraph,
                                                     EnumEncodedValue<BarrierClass> enc, Set<BarrierClass> crossable,
                                                     String mode, int legIndex) {
        List<Map<String, Object>> out = new ArrayList<>();
        Leg leg = legOf(path, queryGraph, enc, crossable);
        if (leg.barriers.isEmpty())
            return out;
        NodeAccess na = graph.getNodeAccess();
        int i = 0;
        while (i < leg.barriers.size()) {
            int j = i;
            // a chain of barriers each within 25 m of the previous one is one crossing (no overlapping crossings)
            while (j + 1 < leg.barriers.size() && leg.barriers.get(j + 1)[0] - leg.barriers.get(j)[0] <= GROUP_M)
                j++;
            double first = leg.barriers.get(i)[0], last = leg.barriers.get(j)[0];
            double back = 0, fwd = leg.length;
            boolean backIsJunction = false, fwdIsJunction = false;
            for (double jn : leg.junctions) {
                if (jn <= first && jn >= back) {
                    back = jn;
                    backIsJunction = true;
                }
                if (jn >= last && jn <= fwd) {
                    fwd = jn;
                    fwdIsJunction = true;
                }
            }
            double w1 = place(first, back, backIsJunction, -1);
            double w2 = place(last, fwd, fwdIsJunction, +1);
            // W37: a side cut short gives the rest of the 25 m to the other side, along that side's own road only
            double prevLast = i > 0 ? leg.barriers.get(i - 1)[0] : Double.NEGATIVE_INFINITY;
            double nextFirst = j + 1 < leg.barriers.size() ? leg.barriers.get(j + 1)[0] : Double.POSITIVE_INFINITY;
            double[] shared = share(w1, w2, outerLimit(w1, back, backIsJunction, (prevLast + first) / 2, -1),
                    outerLimit(w2, fwd, fwdIsJunction, (last + nextFirst) / 2, +1));
            w1 = shared[0];
            w2 = shared[1];
            // W37 step 2: the even pair where the app's re-create is checked to stay exact (only crossing of its leg)
            if (i == 0 && j == leg.barriers.size() - 1 && !request.getHints().has(PIECE_HINT)) {
                double[] even = evenPair(request, legIndex, leg, first, last, w2 - w1);
                if (even != null) {
                    w1 = even[0];
                    w2 = even[1];
                }
            }
            List<Map<String, Object>> barriers = new ArrayList<>();
            BarrierClass cls = BarrierClass.ASK;
            List<String> reasons = new ArrayList<>();
            for (int k = i; k <= j; k++) {
                EdgeIteratorState edge = leg.edges.get((int) leg.barriers.get(k)[1]);
                BarrierClass c = edge.get(enc);
                if (c == BarrierClass.REFUSE)
                    cls = BarrierClass.REFUSE;
                BarrierTable.Row row = table.lookup(edge, na);
                Map<String, Object> b = new LinkedHashMap<>();
                b.put("osm_node", row == null ? -1 : row.osm_node);
                b.put("lat", round(na.getLat(edge.getBaseNode())));
                b.put("lon", round(na.getLon(edge.getBaseNode())));
                b.put("class", c.name().toLowerCase(Locale.ROOT));
                String reason = row == null ? null : ("foot".equals(mode) ? row.foot_reason : row.bike_reason);
                b.put("reason_code", reason);
                b.put("tags", row == null ? Collections.emptyMap() : row.tags);
                barriers.add(b);
                if (reason != null && !reasons.contains(reason))
                    reasons.add(reason);
            }
            GHPoint p1 = leg.at(w1), p2 = leg.at(w2);
            Map<String, Object> c = new LinkedHashMap<>();
            c.put("class", cls.name().toLowerCase(Locale.ROOT));
            c.put("mode", mode);
            c.put("leg", legIndex);
            c.put("reason_codes", reasons);
            c.put("barriers", barriers);
            c.put("w1", Arrays.asList(round(p1.lon), round(p1.lat)));
            c.put("w2", Arrays.asList(round(p2.lon), round(p2.lat)));
            c.put("w1_is_route_point", w1 <= 0);
            c.put("w2_is_route_point", w2 >= leg.length);
            c.put("length_m", Math.round((w2 - w1) * 10) / 10.0);
            c.put(W1_M, w1); // leg metres, turned into point indexes by addPointIndexes, then removed
            c.put(W2_M, w2);
            out.add(c);
            i = j + 1;
        }
        return out;
    }

    /**
     * W1 (dir -1) or W2 (dir +1): 12.5 m from the barrier along the leg, but never past the nearest junction (2 m
     * before it) and never past the leg's end (then the route point itself). If a junction is closer than 2 m, half
     * way to it. Before a junction, at least MIN_W_M from the barrier unless that is past half way to the junction (W35).
     */
    static double place(double barrier, double limit, boolean limitIsJunction, int dir) {
        double want = barrier + dir * HALF_CROSSING_M;
        if (!limitIsJunction)
            return dir < 0 ? Math.max(want, limit) : Math.min(want, limit);
        double stop = limit - dir * JUNCTION_GAP_M;
        if (dir < 0 ? stop >= barrier : stop <= barrier)
            return (barrier + limit) / 2;
        double w = dir < 0 ? Math.max(want, stop) : Math.min(want, stop);
        // W35: with the junction 2-3 m away, "2 m before it" puts W 0-1 m from the barrier; at ~0 m W sits on the barrier
        // point, whose 0 m edge has a node on each side, so the piece the app routes to W can snap across and cross the
        // barrier itself. So W is at least MIN_W_M from the barrier, and never past half way to the junction (a W on the
        // junction node can be reached from another branch, and the piece would not re-create the path).
        double floor = barrier + dir * Math.min(MIN_W_M, Math.abs(limit - barrier) / 2);
        return dir < 0 ? Math.min(w, floor) : Math.max(w, floor);
    }

    /**
     * W37: how far out (leg metres) W1 (dir -1) or W2 (dir +1), now at w, may move and stay on the barrier's own road:
     * 2 m before its junction (never inward of w), else the leg's end (then W is the route point), and never past half
     * way to the neighbouring crossing's barrier on the same leg (middle). Past a junction W would sit on an edge reachable
     * from both ends, and the app's plain /route to W1 (from W2) could take another way than the path (owner A55, W37).
     */
    static double outerLimit(double w, double limit, boolean limitIsJunction, double middle, int dir) {
        boolean junction = limitIsJunction && (dir < 0 ? limit >= middle : limit <= middle);
        double end = dir < 0 ? Math.max(limit, middle) : Math.min(limit, middle);
        if (!junction)
            return end;
        double stop = end - dir * JUNCTION_GAP_M;
        return dir < 0 ? Math.min(w, stop) : Math.max(w, stop);
    }

    /**
     * W37: W1 / W2 together CROSSING_M apart along the path where the roads allow it (owner A55: two waypoints far
     * enough apart on the map). The shortfall goes to W2 up to max2, the rest to W1 down to min1.
     */
    static double[] share(double w1, double w2, double min1, double max2) {
        double deficit = CROSSING_M - (w2 - w1);
        if (deficit <= 0)
            return new double[]{w1, w2};
        double d2 = Math.min(Math.max(0, max2 - w2), deficit);
        double d1 = Math.min(Math.max(0, w1 - min1), deficit - d2);
        return new double[]{w1 - d1, w2 + d2};
    }

    /**
     * W37 step 2 (owner A56: "Uneven pair is ok if no "even pair" can be easily done. On a straight road I expect a
     * even pair."): W1 / W2 12.5 m either side even where that puts one past a junction, when
     * <ul>
     * <li>neither is the route point or within 2 m of a junction (a W in that band goes 2 m past the junction when the
     * junction is the nearer one, else stays 2 m before it; on the junction node a piece can arrive from another
     * branch, W35);</li>
     * <li>the path between them strays at most EVEN_MAX_CORNER_M from the straight line (the direct segment would cut
     * the corner otherwise);</li>
     * <li>the app's own re-create, which the server runs here: plain /route + flag from the leg's start to W1 and from
     * W2 to the leg's end, gives exactly the path's edges before W1 and after W2, with no crossing of its own. On the
     * barrier's own road that holds by construction (the only way in or out is through the junction); past a junction
     * turn costs can make the plain route arrive from the other end, so it is checked.</li>
     * </ul>
     * The even pair is never shorter than step 1's pair (sharedM). Null when the pair is not used: then the step 1
     * points stand (on the barrier's own roads, possibly uneven).
     */
    private double[] evenPair(GHRequest request, int legIndex, Leg leg, double first, double last, double sharedM) {
        double e1 = outOfJunctionBand(first - HALF_CROSSING_M, first, -1, leg.junctions);
        double e2 = outOfJunctionBand(last + HALF_CROSSING_M, last, +1, leg.junctions);
        if (e1 <= 0 || e2 >= leg.length || e2 - e1 < sharedM - 0.05)
            return null; // a route point closer, or the band left the pair shorter than step 1's
        boolean past1 = junctionBetween(leg.junctions, e1, first), past2 = junctionBetween(leg.junctions, last, e2);
        if (!past1 && !past2)
            return null; // both on the barrier's own roads: place() and share() already gave the pair
        if (cornerCut(leg, e1, e2) > EVEN_MAX_CORNER_M)
            return null;
        BarrierRouter plain = new BarrierRouter(graph, encodingManager, locationIndex, profilesByName,
                pathDetailsBuilderFactory, translationMap, routerConfig, weightingFactory, chGraphs, landmarks, table);
        if (past1) {
            List<Double> headings = request.getHeadings();
            Double h = headings.size() > legIndex ? headings.get(legIndex) : null;
            IntArrayList want = edgeIds(leg.edges.subList(0, edgeAt(leg, e1) + 1));
            if (!want.equals(piece(plain, request, request.getPoints().get(legIndex), leg.at(e1), h)))
                return null;
        }
        if (past2) {
            IntArrayList want = edgeIds(leg.edges.subList(edgeAt(leg, e2), leg.edges.size()));
            if (!want.equals(piece(plain, request, leg.at(e2), request.getPoints().get(legIndex + 1), null)))
                return null;
        }
        return new double[]{e1, e2};
    }

    /** s moved out of the 2 m band of a junction: past it if the junction is nearer the barrier, else before it */
    static double outOfJunctionBand(double s, double barrier, int dir, List<Double> junctions) {
        for (int round = 0; round < 4; round++) {
            boolean moved = false;
            for (double jn : junctions)
                if (Math.abs(s - jn) < JUNCTION_GAP_M - 1e-9) {
                    s = Math.abs(jn - barrier) < Math.abs(s - barrier) ? jn + dir * JUNCTION_GAP_M : jn - dir * JUNCTION_GAP_M;
                    moved = true;
                }
            if (!moved)
                break;
        }
        return s;
    }

    static boolean junctionBetween(List<Double> junctions, double a, double b) {
        for (double jn : junctions)
            if (jn > Math.min(a, b) && jn < Math.max(a, b))
                return true;
        return false;
    }

    /** the largest distance [m] of the leg's points strictly between s1 and s2 from the straight line between them */
    private static double cornerCut(Leg leg, double s1, double s2) {
        GHPoint p1 = leg.at(s1), p2 = leg.at(s2);
        double mLat = 111_320, mLon = 111_320 * Math.cos(Math.toRadians(p1.lat)); // local plane, metres
        double bx = (p2.lon - p1.lon) * mLon, by = (p2.lat - p1.lat) * mLat, bb = bx * bx + by * by, worst = 0;
        for (double[] p : leg.pts) {
            if (p[2] <= s1 || p[2] >= s2)
                continue;
            double px = (p[1] - p1.lon) * mLon, py = (p[0] - p1.lat) * mLat;
            double t = bb <= 0 ? 0 : Math.max(0, Math.min(1, (px * bx + py * by) / bb));
            worst = Math.max(worst, Math.hypot(px - t * bx, py - t * by));
        }
        return worst;
    }

    /** index of the leg's edge that holds position s */
    private static int edgeAt(Leg leg, double s) {
        for (int i = 0; i < leg.edgeEnd.size(); i++)
            if (leg.edgeEnd.get(i) >= s)
                return i;
        return leg.edgeEnd.size() - 1;
    }

    /** the edges' ids as the edge_id path detail gives them (a virtual edge as its original), repeats collapsed */
    private static IntArrayList edgeIds(List<EdgeIteratorState> edges) {
        IntArrayList out = new IntArrayList(edges.size());
        for (EdgeIteratorState e : edges) {
            int id = e instanceof VirtualEdgeIteratorState
                    ? GHUtility.getEdgeFromEdgeKey(((VirtualEdgeIteratorState) e).getOriginalEdgeKey()) : e.getEdge();
            if (out.isEmpty() || out.get(out.size() - 1) != id)
                out.add(id);
        }
        return out;
    }

    /**
     * The app's re-create of one piece: plain /route + flag from a to b, built as /personal_route's pin step builds
     * the app's request (RecreateVias.plainRequest: nothing personal or generating). Its edges, or null when it fails
     * or carries a crossing of its own.
     */
    private static IntArrayList piece(BarrierRouter plain, GHRequest request, GHPoint a, GHPoint b, Double heading) {
        GHRequest two = new GHRequest(a, b).setProfile(request.getProfile());
        two.setLocale(request.getLocale());
        two.setCustomModel(request.getCustomModel());
        two.setSnapPreventions(request.getSnapPreventions());
        two.getHints().putAll(request.getHints());
        if (heading != null && !Double.isNaN(heading))
            two.setHeadings(Arrays.asList(heading, Double.NaN));
        GHRequest r = RecreateVias.plainRequest(two);
        if (r == null)
            return null;
        r.getHints().remove(PASS_HINT);
        r.getHints().putObject(HINT, VERSION);
        r.getHints().putObject(PIECE_HINT, true);
        GHResponse rsp = plain.route(r);
        if (rsp.hasErrors())
            return null;
        Object hint = rsp.getHints().getObject(HINT, null);
        if (hint instanceof Map) {
            Object paths = ((Map<?, ?>) hint).get("paths");
            if (paths instanceof List && !((List<?>) paths).isEmpty()) {
                Object cs = ((Map<?, ?>) ((List<?>) paths).get(0)).get("crossings");
                if (cs instanceof List && !((List<?>) cs).isEmpty())
                    return null;
            }
        }
        return RecreateVias.edgeIds(rsp.getBest());
    }

    /**
     * W36: whether the leg's start point, not its end, is the one behind the refused barrier. Read from the import's
     * island marking with barriers closed: the start's snapped edge is in an island and the end's is not. When both or
     * neither are marked it can't be told, and the end is named (as before).
     */
    static boolean startIsBehind(List<Snap> snaps, int leg, BooleanEncodedValue island) {
        if (island == null || leg + 1 >= snaps.size())
            return false;
        return snaps.get(leg).getClosestEdge().get(island) && !snaps.get(leg + 1).getClosestEdge().get(island);
    }

    private Map<String, Object> refusalOf(Map<String, Object> crossing, int leg, boolean startIsBehind) {
        @SuppressWarnings("unchecked")
        List<Map<String, Object>> barriers = (List<Map<String, Object>>) crossing.get("barriers");
        Map<String, Object> barrier = barriers.get(0);
        for (Map<String, Object> b : barriers)
            if ("refuse".equals(b.get("class"))) {
                barrier = b;
                break;
            }
        // W36: the point behind the barrier (the leg's end unless its start is the one in the island), and the nearest
        // approach on the reachable side of the crossing (W1 when the end is behind, W2 when the start is)
        int pointIndex = startIsBehind ? leg : leg + 1;
        Map<String, Object> r = new LinkedHashMap<>();
        r.put("message", "Point " + pointIndex + " can only be reached through a closed barrier ("
                + barrier.get("reason_code") + ") at " + barrier.get("lat") + "," + barrier.get("lon"));
        r.put("details", "BarrierRefused"); // replaces the class name in GraphHopper's error hint
        r.put("point_index", pointIndex);
        r.put("leg_index", leg);
        r.put("mode", crossing.get("mode"));
        r.put("class", "refuse");
        r.put("reason_code", barrier.get("reason_code"));
        r.put("barrier", barrier);
        r.put("nearest_approach", crossing.get(startIsBehind ? "w2" : "w1"));
        // the refused crossing in the ask-crossing shape (owner 2026-11-02: "Draw a direct line" = the same ~25 m
        // W1 / direct / W2 as an ask crossing); placed along the path through it (the ask_refuse search), §1.5 rules
        Map<String, Object> c = new LinkedHashMap<>();
        for (String k : new String[]{"class", "mode", "reason_codes", "barriers", "w1", "w2", "w1_is_route_point",
                "w2_is_route_point", "length_m"})
            c.put(k, crossing.get(k));
        c.put("class", "refuse");
        r.put("crossing", c);
        return r;
    }

    // ---------------------------------------------------------------------------------------------- notices

    private static long cell(double lat, double lon) {
        return BarrierTable.cell(lat, lon);
    }

    /**
     * For a router subclass that adds paths after {@link #route} (e.g. /personal_route's bit_of_new variations): gives
     * each added path its {@code hints.barriers.paths[i]} entry, no crossings and its opening-hours notices, so there is
     * one entry per path. Flag only; does nothing without the flag or without the hint.
     */
    @SuppressWarnings("unchecked")
    public void addNoticesForAddedPaths(GHRequest request, GHResponse rsp) {
        if (!isOn(request) || rsp.hasErrors())
            return;
        Object b = rsp.getHints().getObject(HINT, null);
        if (!(b instanceof Map))
            return;
        Object listed = ((Map<String, Object>) b).get("paths");
        if (!(listed instanceof List))
            return;
        List<Map<String, Object>> paths = (List<Map<String, Object>>) listed;
        Profile profile = profilesByName.get(request.getProfile());
        BarrierClass.Mode mode = profile == null ? null : BarrierProfiles.modeOf(profile);
        for (int p = paths.size(); p < rsp.getAll().size(); p++) {
            Map<String, Object> pm = new LinkedHashMap<>();
            pm.put("crossings", Collections.emptyList());
            pm.put("notices", mode == null ? Collections.emptyList() : noticesOf(rsp.getAll().get(p).getPoints(), mode));
            paths.add(pm);
        }
    }

    /** Puts {@code hints.barriers} on the response: version, and per path its crossings and notices. */
    @SuppressWarnings("unchecked")
    private void addNotices(GHRequest request, GHResponse rsp) {
        if (rsp.hasErrors())
            return;
        Profile profile = profilesByName.get(request.getProfile());
        BarrierClass.Mode mode = profile == null ? null : BarrierProfiles.modeOf(profile);
        Object stored = rsp.getHints().getObject("barriers.crossings", null);
        List<Map<String, Object>> crossings = stored == null ? Collections.emptyList() : (List<Map<String, Object>>) stored;
        rsp.getHints().remove("barriers.crossings");
        List<Map<String, Object>> paths = new ArrayList<>();
        for (int p = 0; p < rsp.getAll().size(); p++) {
            Map<String, Object> pm = new LinkedHashMap<>();
            pm.put("crossings", p == 0 ? crossings : Collections.emptyList());
            pm.put("notices", mode == null ? Collections.emptyList() : noticesOf(rsp.getAll().get(p).getPoints(), mode));
            paths.add(pm);
        }
        Map<String, Object> b = new LinkedHashMap<>();
        b.put("version", VERSION);
        b.put("paths", paths);
        rsp.getHints().putObject(HINT, b);
    }

    private List<Map<String, Object>> noticesOf(PointList pts, BarrierClass.Mode mode) {
        List<Map<String, Object>> out = new ArrayList<>();
        if (noticeCells.isEmpty() || pts == null || pts.size() < 2)
            return out;
        Set<BarrierTable.Row> seen = new LinkedHashSet<>();
        for (int i = 1; i < pts.size(); i++) {
            double aLat = pts.getLat(i - 1), aLon = pts.getLon(i - 1), bLat = pts.getLat(i), bLon = pts.getLon(i);
            long c0 = cell(Math.min(aLat, bLat), Math.min(aLon, bLon)), c1 = cell(Math.max(aLat, bLat), Math.max(aLon, bLon));
            long latLo = Math.floorDiv(c0, 1_000_000L), latHi = Math.floorDiv(c1, 1_000_000L);
            long lonLo = Math.floorMod(c0, 1_000_000L), lonHi = Math.floorMod(c1, 1_000_000L);
            for (long la = latLo; la <= latHi; la++)
                for (long lo = lonLo; lo <= lonHi; lo++) {
                    List<BarrierTable.Row> rows = noticeCells.get(la * 1_000_000L + lo);
                    if (rows == null)
                        continue;
                    for (BarrierTable.Row r : rows) {
                        if (!BarrierClass.NOTICE.name().equals(mode == BarrierClass.Mode.FOOT ? r.foot : r.bike))
                            continue;
                        // a path that starts or ends at the barrier does not pass through it
                        if (DIST_EARTH.calcDist(r.lat, r.lon, pts.getLat(0), pts.getLon(0)) <= NOTICE_M
                                || DIST_EARTH.calcDist(r.lat, r.lon, pts.getLat(pts.size() - 1), pts.getLon(pts.size() - 1)) <= NOTICE_M)
                            continue;
                        if (distToSegment(r.lat, r.lon, aLat, aLon, bLat, bLon) <= NOTICE_M)
                            seen.add(r);
                    }
                }
        }
        for (BarrierTable.Row r : seen) {
            Map<String, Object> n = new LinkedHashMap<>();
            n.put("type", "opening_hours");
            n.put("osm_node", r.osm_node);
            n.put("lat", round(r.lat));
            n.put("lon", round(r.lon));
            n.put("opening_hours", r.tags.get("opening_hours"));
            n.put("barrier", r.tags.get("barrier"));
            out.add(n);
        }
        return out;
    }

    private static double distToSegment(double lat, double lon, double aLat, double aLon, double bLat, double bLon) {
        if (DIST_EARTH.validEdgeDistance(lat, lon, aLat, aLon, bLat, bLon))
            return DIST_EARTH.calcDenormalizedDist(DIST_EARTH.calcNormalizedEdgeDistance(lat, lon, aLat, aLon, bLat, bLon));
        return Math.min(DIST_EARTH.calcDist(lat, lon, aLat, aLon), DIST_EARTH.calcDist(lat, lon, bLat, bLon));
    }

    private static double round(double v) {
        return Math.round(v * 1e6) / 1e6;
    }
}
