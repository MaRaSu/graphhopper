package com.graphhopper.trailmap.analysis.gravel;

import com.carrotsearch.hppc.LongArrayList;
import com.graphhopper.routing.ev.EnumEncodedValue;
import com.graphhopper.routing.ev.IntEncodedValue;
import com.graphhopper.routing.util.AllEdgesIterator;
import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.trailmap.TrailmapGraphHopper;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRole;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRoleClassifier;
import com.graphhopper.trailmap.mtk.MtkWayAttrsParser;
import com.graphhopper.trailmap.shared.GravelScale;
import com.graphhopper.trailmap.shared.PredictedSurface;
import com.graphhopper.util.DistanceCalcEarth;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.*;

import static org.junit.jupiter.api.Assertions.*;

/**
 * The gravel analysis import with an MTK file (gravel.mtk_file): the stored gravel_scale / predicted_surface
 * are the production MTK unit's (what the baseline and routing use), the osm_* copies keep the OSM-only values
 * (what the near-miss passes use), and the near-miss {@code mtk} attribute says what routing took from MTK.
 *
 * Fixture (all untagged except where said), each way its own column of nodes 0.001° (~111 m) apart:
 * - 1011 track, sidecar 0–0.45 ajotie, 0.45–1 polku; road 5000 crosses it at its 3rd node, so its first edge
 *   gets gravel 1 and its second keeps 3 → mtk "mixed";
 * - 1012 track, sidecar ajotie all along → gravel 1, mtk "ajotie";
 * - 1013 track with surface=unpaved, sidecar ajopolku → OSM wins, unchanged, mtk "none";
 * - 5000 residential, sidecar unpaved → predicted_surface changes, mtk "unpaved";
 * - 1014 track, a sidecar row but not in the near-miss way set → gets no attribute.
 */
class GravelMtkInputsTest {

    @TempDir
    Path tmp;

    static final double LAT0 = 60.0, LON = 24.0, STEP = 0.001;

    /** way id → its node ids and coordinates */
    final Map<Long, long[]> wayNodes = new LinkedHashMap<>();
    final Map<Long, double[][]> wayPts = new LinkedHashMap<>();
    final Map<Long, double[]> nodes = new LinkedHashMap<>();

    void track(long id, long firstNode, double lon) {
        long[] n = new long[5];
        double[][] p = new double[5][];
        for (int i = 0; i < 5; i++) {
            n[i] = firstNode + i;
            p[i] = new double[]{LAT0 + i * STEP, lon};
            nodes.put(n[i], p[i]);
        }
        wayNodes.put(id, n);
        wayPts.put(id, p);
    }

    String osm() {
        nodes.clear();
        wayNodes.clear();
        wayPts.clear();
        track(1011, 101, LON);
        track(1012, 201, LON + 0.01);
        track(1013, 301, LON + 0.02);
        track(1014, 401, LON + 0.03);
        // road 5000: west end, crosses 1011 at node 103, east end
        nodes.put(501L, new double[]{LAT0 + 2 * STEP, LON - 0.002});
        nodes.put(502L, new double[]{LAT0 + 2 * STEP, LON + 0.002});
        wayNodes.put(5000L, new long[]{501, 103, 502});
        wayPts.put(5000L, new double[][]{nodes.get(501L), nodes.get(103L), nodes.get(502L)});

        StringBuilder s = new StringBuilder("<?xml version='1.0' encoding='UTF-8'?>\n<osm version='0.6'>\n");
        for (Map.Entry<Long, double[]> n : nodes.entrySet())
            s.append(String.format(Locale.ROOT, "<node id='%d' lat='%.7f' lon='%.7f'/>\n", n.getKey(),
                    n.getValue()[0], n.getValue()[1]));
        for (Map.Entry<Long, long[]> w : wayNodes.entrySet()) {
            s.append("<way id='").append(w.getKey()).append("'>");
            for (long n : w.getValue()) s.append("<nd ref='").append(n).append("'/>");
            if (w.getKey() == 5000L) s.append("<tag k='highway' v='residential'/>");
            else s.append("<tag k='highway' v='track'/>");
            if (w.getKey() == 1013L) s.append("<tag k='surface' v='unpaved'/>");
            s.append("</way>\n");
        }
        return s.append("</osm>\n").toString();
    }

    String hash(long id) {
        LongArrayList l = new LongArrayList();
        l.add(wayNodes.get(id));
        return String.format("%016x", MtkWayAttrsParser.nodeIdsHash(l));
    }

    double len(long id) {
        double[][] p = wayPts.get(id);
        double d = 0;
        for (int i = 1; i < p.length; i++)
            d += DistanceCalcEarth.DIST_EARTH.calcDist(p[i - 1][0], p[i - 1][1], p[i][0], p[i][1]);
        return d;
    }

    String row(long id, String from, String to, String cls, String paved) {
        return String.format(Locale.ROOT, "%d,%s,%.1f,%s,%s,%s,0.9,%s,%s,0.9,2026-10,t\n", id, hash(id), len(id),
                from, to, cls, paved, paved.isEmpty() ? "0" : "0.9");
    }

    Path writeFixture() throws IOException {
        Path osm = tmp.resolve("fixture.osm");
        Files.writeString(osm, osm());
        return osm;
    }

    Path sidecar() throws IOException {
        osm(); // the fixture's node ids and coordinates, for the hashes and lengths
        String rows = "way_id,node_ids_hash,way_len_m,from_frac,to_frac,mtk_class,class_share,mtk_paved,paved_share,"
                + "match_share,mtk_snapshot,matcher_version\n"
                + row(1011, "0.0000", "0.4500", "ajotie", "")
                + row(1011, "0.4500", "1.0000", "polku", "")
                + row(1012, "0.0000", "1.0000", "ajotie", "")
                + row(1013, "0.0000", "1.0000", "ajopolku", "")
                + row(1014, "0.0000", "1.0000", "ajotie", "")
                + row(5000, "0.0000", "1.0000", "", "unpaved");
        Path f = tmp.resolve("sidecar.csv");
        Files.writeString(f, rows);
        return f;
    }

    TrailmapGraphHopper importWith(String name, String mtkFile) throws IOException {
        Path osm = writeFixture();
        return GravelSegmentTool.buildAndImport(osm.toString(), tmp.resolve(name).toString(), 0, 3000, mtkFile);
    }

    /** way id → the edge values of one encoded value, in edge order */
    static <E extends Enum<E>> Map<Long, List<E>> perWay(BaseGraph g, EncodingManager em, String key, Class<E> c) {
        EnumEncodedValue<E> enc = em.getEnumEncodedValue(key, c);
        IntEncodedValue wid = em.getIntEncodedValue("osm_way_id");
        Map<Long, List<E>> m = new TreeMap<>();
        AllEdgesIterator it = g.getAllEdges();
        while (it.next())
            m.computeIfAbsent((long) it.get(wid), k -> new ArrayList<>()).add(it.get(enc));
        return m;
    }

    @Test
    void mtkFileSetsRoutingValuesAndKeepsOsmCopies() throws IOException {
        TrailmapGraphHopper h = importWith("g-mtk", sidecar().toString());
        try {
            BaseGraph g = h.getBaseGraph();
            EncodingManager em = h.getEncodingManager();
            assertTrue(GravelSegmentTool.hasOsmCopies(em));
            Map<Long, List<GravelScale>> gs = perWay(g, em, GravelScale.KEY, GravelScale.class);
            Map<Long, List<GravelScale>> osmGs = perWay(g, em, GravelImportRegistry.OSM_GRAVEL_SCALE, GravelScale.class);
            Map<Long, List<PredictedSurface>> ps = perWay(g, em, PredictedSurface.KEY, PredictedSurface.class);
            Map<Long, List<PredictedSurface>> osmPs =
                    perWay(g, em, GravelImportRegistry.OSM_PREDICTED_SURFACE, PredictedSurface.class);

            // OSM copies: an untagged track is gravel 3 everywhere, whatever MTK says
            for (long w : new long[]{1011, 1012, 1014})
                for (GravelScale v : osmGs.get(w)) assertEquals(GravelScale.THREE, v, "osm copy of " + w);
            // routing values: ajotie → 1; the polku part of 1011 unchanged
            for (GravelScale v : gs.get(1012L)) assertEquals(GravelScale.ONE, v);
            assertEquals(Arrays.asList(GravelScale.ONE, GravelScale.THREE), gs.get(1011L));
            // OSM wins on a surface-tagged track
            assertEquals(osmGs.get(1013L), gs.get(1013L));
            // road: MTK unpaved changes predicted_surface, the copy keeps the OSM value
            assertNotEquals(osmPs.get(5000L), ps.get(5000L));

            // the classifier inputs: routing (baseline) sees 1012 as TARGET, near-miss sees an OSM track candidate
            GravelAnalysisConfig cfg = new GravelAnalysisConfig();
            EdgeRoleClassifier routing = EdgeRoleClassifier.create(cfg, em);
            GravelSegmentTool.ClassifierInputs in = GravelSegmentTool.nearMissInputs(em);
            assertEquals(GravelImportRegistry.OSM_GRAVEL_SCALE, in.gravelScale);
            EdgeRoleClassifier nearMiss = EdgeRoleClassifier.create(cfg, em, in.gravelScale, in.mtbScale,
                    in.predictedSurface);
            IntEncodedValue wid = em.getIntEncodedValue("osm_way_id");
            AllEdgesIterator it = g.getAllEdges();
            int seen = 0;
            while (it.next()) {
                if (it.get(wid) != 1012) continue;
                seen++;
                assertEquals(EdgeRole.TARGET, routing.classify(it));
                assertEquals(EdgeRole.ANCHOR, nearMiss.classify(it));
                assertTrue(nearMiss.isTrackCandidate(it));
            }
            assertTrue(seen > 0);

            // the near-miss attribute
            Map<Long, String[]> attrs = new HashMap<>();
            for (long w : new long[]{1011, 1012, 1013, 5000})
                attrs.put(w, new String[]{"3", "track", "x", null, "track"});
            Set<Long> ways = new TreeSet<>(Arrays.asList(1011L, 1012L, 1013L, 5000L));
            GravelSegmentTool.addMtkAttribute(g, em, ways, attrs);
            assertEquals("mixed", attrs.get(1011L)[5]);
            assertEquals("ajotie", attrs.get(1012L)[5]);
            assertEquals("none", attrs.get(1013L)[5]);
            assertEquals("unpaved", attrs.get(5000L)[5]);
            assertFalse(attrs.containsKey(1014L), "a sidecar way outside the near-miss set gets nothing");
        } finally {
            h.close();
        }
    }

    @Test
    void noMtkFileIsTodaysImport() throws IOException {
        TrailmapGraphHopper h = importWith("g-off", "");
        try {
            EncodingManager em = h.getEncodingManager();
            assertFalse(GravelSegmentTool.hasOsmCopies(em));
            assertSame(GravelSegmentTool.ROUTING_INPUTS, GravelSegmentTool.nearMissInputs(em));
            Map<Long, String[]> attrs = new HashMap<>();
            attrs.put(1012L, new String[]{"3", "track", "x", null, "track"});
            GravelSegmentTool.addMtkAttribute(h.getBaseGraph(), em, Collections.singleton(1012L), attrs);
            assertEquals(5, attrs.get(1012L).length, "no mtk attribute without an MTK import");
        } finally {
            h.close();
        }
    }

    @Test
    void missingMtkFileChangesNoValue() throws IOException {
        TrailmapGraphHopper h = importWith("g-missing", tmp.resolve("no-such-sidecar.csv.gz").toString());
        try {
            BaseGraph g = h.getBaseGraph();
            EncodingManager em = h.getEncodingManager();
            assertTrue(GravelSegmentTool.hasOsmCopies(em));
            assertEquals(perWay(g, em, GravelImportRegistry.OSM_GRAVEL_SCALE, GravelScale.class),
                    perWay(g, em, GravelScale.KEY, GravelScale.class));
            assertEquals(perWay(g, em, GravelImportRegistry.OSM_PREDICTED_SURFACE, PredictedSurface.class),
                    perWay(g, em, PredictedSurface.KEY, PredictedSurface.class));
            Map<Long, String[]> attrs = new HashMap<>();
            attrs.put(1012L, new String[]{"3", "track", "x", null, "track"});
            GravelSegmentTool.addMtkAttribute(g, em, Collections.singleton(1012L), attrs);
            assertEquals(5, attrs.get(1012L).length, "inactive overlay: no mtk attribute, today's output");
        } finally {
            h.close();
        }
    }
}
