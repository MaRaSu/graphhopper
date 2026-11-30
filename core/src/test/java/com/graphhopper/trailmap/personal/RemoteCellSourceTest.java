package com.graphhopper.trailmap.personal;

import com.sun.net.httpserver.HttpServer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.net.InetSocketAddress;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.attribute.FileTime;
import java.time.Duration;
import java.util.ArrayList;
import java.util.List;
import java.util.zip.GZIPOutputStream;

import static org.junit.jupiter.api.Assertions.*;

/**
 * The activity-service fetch with its disk copy, against a local stand-in server: 200 / 304 / 204 / 404, the secret,
 * the service being down, broken disk copies and the age-based cleanup.
 */
public class RemoteCellSourceTest {

    @TempDir
    Path disk;

    private HttpServer server;
    private String base;
    private final List<String> seen = new ArrayList<>();
    /** What the stand-in answers: status, ETag, CSV body; null status = close without answering. */
    private volatile int status = 200;
    private volatile String etag = "\"b1\"";
    private volatile String csv = "x,y,rides\n1,2,3\n4,5,6\n";

    @BeforeEach
    void start() throws IOException {
        server = HttpServer.create(new InetSocketAddress("127.0.0.1", 0), 0);
        server.createContext("/internal/cells", ex -> {
            String inm = ex.getRequestHeaders().getFirst("If-None-Match");
            seen.add(ex.getRequestURI().getPath() + " auth=" + ex.getRequestHeaders().getFirst("Authorization") + " inm=" + inm);
            if (status == 200 && etag.equals(inm)) {
                ex.sendResponseHeaders(304, -1);
            } else if (status == 200) {
                byte[] body = gzip(csv);
                ex.getResponseHeaders().add("ETag", etag);
                ex.sendResponseHeaders(200, body.length);
                ex.getResponseBody().write(body);
            } else {
                ex.sendResponseHeaders(status, -1);
            }
            ex.close();
        });
        server.setExecutor(java.util.concurrent.Executors.newCachedThreadPool()); // a stalled answer must not block the next
        server.start();
        base = "http://127.0.0.1:" + server.getAddress().getPort() + "/internal/cells";
    }

    @AfterEach
    void stop() {
        server.stop(0);
    }

    /** The explicit 30-day fixture these tests were written with (not the production setting's range). */
    private CellDiskCache cache;

    private RemoteCellSource source(String url) {
        if (cache == null) {
            cache = new CellDiskCache(disk, 30L * 86_400_000L, 512L << 20);
            cache.pass(); // the first pass counts the total, as at start
        }
        return new RemoteCellSource(url, "s3cret", cache, Duration.ofSeconds(2), Duration.ofSeconds(5));
    }

    private static byte[] gzip(String s) throws IOException {
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        try (GZIPOutputStream z = new GZIPOutputStream(out)) {
            z.write(s.getBytes(StandardCharsets.UTF_8));
        }
        return out.toByteArray();
    }

    @Test
    void fetchesThenRevalidatesWithTheEtag() throws IOException {
        RemoteCellSource s = source(base);
        PersonalCellSource.Loaded l = s.load("uid1", "cycling_lifetime");
        assertEquals(2, l.cells.size());
        assertEquals("\"b1\"", l.version);
        assertEquals("/internal/cells/uid1/cycling_lifetime auth=Bearer s3cret inm=null", seen.get(0));

        // the next load (after the memory entry was dropped) asks with the ETag and gets a 304
        l = s.load("uid1", "cycling_lifetime");
        assertEquals(2, l.cells.size());
        assertEquals("/internal/cells/uid1/cycling_lifetime auth=Bearer s3cret inm=\"b1\"", seen.get(1));

        // a new build replaces the disk copy
        etag = "\"b2\"";
        csv = "x,y,rides\n1,2,3\n";
        l = s.load("uid1", "cycling_lifetime");
        assertEquals(1, l.cells.size());
        assertEquals("\"b2\"", l.version);
        assertEquals(1, source(base).load("uid1", "cycling_lifetime").cells.size());
    }

    @Test
    void noCellsOrUnknownSetRoutesPlainAndDropsTheDiskCopy() throws IOException {
        RemoteCellSource s = source(base);
        assertNotNull(s.load("uid1", "cycling_lifetime"));
        status = 204;
        assertNull(s.load("uid1", "cycling_lifetime"));
        assertTrue(s.diskFiles().isEmpty());
        status = 404;
        assertNull(s.load("uid1", "nope"));
    }

    @Test
    void serviceDownUsesTheDiskCopyElseNone() throws IOException {
        assertNotNull(source(base).load("uid1", "cycling_lifetime"));
        status = 503;
        PersonalCellSource.Loaded l = source(base).load("uid1", "cycling_lifetime");
        assertEquals(2, l.cells.size());
        server.stop(0);
        l = source(base).load("uid1", "cycling_lifetime");
        assertEquals(2, l.cells.size(), "connection refused: the disk copy");
        assertNull(source(base).load("uid2", "cycling_lifetime"), "no disk copy: plain routing");
    }

    @Test
    void serverErrorUsesTheDiskCopyElseNone() throws IOException {
        assertNotNull(source(base).load("uid1", "cycling_lifetime"));
        status = 500;
        assertEquals(2, source(base).load("uid1", "cycling_lifetime").cells.size(), "500: the disk copy");
        assertNull(source(base).load("uid2", "cycling_lifetime"), "500 and no disk copy: plain routing");
        status = 401; // wrong secret on our side
        assertNull(source(base).load("uid2", "cycling_lifetime"));
    }

    @Test
    void garbageBodyIsNotUsedAndNotKept() throws IOException {
        assertNotNull(source(base).load("uid1", "cycling_lifetime"));
        server.removeContext("/internal/cells");
        server.createContext("/internal/cells", ex -> {
            byte[] b = {0x1f, (byte) 0x8b, 1, 2, 3}; // gzip magic, then nonsense
            ex.getResponseHeaders().add("ETag", "\"bad\"");
            ex.sendResponseHeaders(200, b.length);
            ex.getResponseBody().write(b);
            ex.close();
        });
        PersonalCellSource.Loaded l = source(base).load("uid1", "cycling_lifetime");
        assertEquals("\"b1\"", l.version, "the old disk copy, not the broken answer");
        assertNull(source(base).load("uid2", "cycling_lifetime"));
    }

    /** A service that sends its headers and then stalls (or never answers) is cut at the timeout, headers and body together. */
    @Test
    void slowOrStalledAnswerIsCutAtTheTimeout() throws IOException {
        server.removeContext("/internal/cells");
        server.createContext("/internal/cells", ex -> {
            seen.add(ex.getRequestURI().getPath() + " auth=" + ex.getRequestHeaders().getFirst("Authorization"));
            try {
                if (ex.getRequestURI().getPath().endsWith("/stall-body")) {
                    ex.sendResponseHeaders(200, 100);
                    Thread.sleep(15_000);
                } else {
                    Thread.sleep(15_000); // no headers at all
                }
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            ex.close();
        });
        RemoteCellSource s = new RemoteCellSource(base, "s3cret", new CellDiskCache(disk, 30L * 86_400_000L, 512L << 20),
                Duration.ofMillis(500), Duration.ofMillis(1000));
        for (String set : new String[]{"stall-body", "stall-headers"}) {
            long t0 = System.currentTimeMillis();
            assertNull(s.load("uid1", set), set + ": plain routing");
            long ms = System.currentTimeMillis() - t0;
            assertTrue(ms < 2_500, set + " took " + ms + " ms with a 1 s timeout");
        }
        assertTrue(seen.stream().allMatch(x -> x.endsWith("auth=Bearer s3cret")), "the secret header arrives");
    }

    @Test
    void brokenOrHalfWrittenDiskCopyIsIgnored() throws IOException {
        RemoteCellSource s = source(base);
        s.load("uid1", "cycling_lifetime");
        Path gz = disk.resolve("uid1").resolve("cycling_lifetime.csv.gz");
        Files.write(gz, new byte[]{1, 2, 3}); // size no longer matches the meta
        seen.clear();
        assertEquals(2, s.load("uid1", "cycling_lifetime").cells.size());
        assertEquals("/internal/cells/uid1/cycling_lifetime auth=Bearer s3cret inm=null", seen.get(0), "no ETag sent for a broken copy");
        assertEquals(gzip(csv).length, Files.size(gz), "repaired");
    }

    @Test
    void badUserIdIsRefusedBeforeAnyRequest() {
        assertThrows(IllegalArgumentException.class, () -> source(base).load("../etc", "x"));
        assertThrows(IllegalArgumentException.class, () -> source(base).load("a/b", "x"));
        // a set name must not leave the user's disk folder (another user's copy, or any file)
        assertThrows(IllegalArgumentException.class, () -> source(base).load("uid1", "../victim/cycling_lifetime"));
        assertThrows(IllegalArgumentException.class, () -> source(base).load("uid1", "/etc/passwd"));
        assertThrows(IllegalArgumentException.class, () -> source(base).load("uid1", ""));
        assertTrue(seen.isEmpty());
    }

    @Test
    void cleanupDeletesCopiesUnusedFor30Days() throws IOException {
        RemoteCellSource s = source(base);
        s.load("uid1", "a");
        s.load("uid2", "b");
        FileTime old = FileTime.fromMillis(System.currentTimeMillis() - 31L * 86_400_000L);
        for (String f : new String[]{"a.csv.gz", "a.meta"})
            Files.setLastModifiedTime(disk.resolve("uid1").resolve(f), old);
        cache.pass(); // the moved sweep
        List<Path> left = s.diskFiles();
        assertEquals(2, left.size());
        assertTrue(left.stream().allMatch(p -> p.startsWith(disk.resolve("uid2"))));
    }

    private static final long DAY = 86_400_000L;

    /**
     * Critical (a), W65: the service turns 404 after the first load (ride deleted, set rebuilt away); a user looked up
     * continuously is served from RAM until the entry's maximum age, then gets no cells, and the copy and its folder go.
     */
    @Test
    void continuousUseSeesTheDeletionOnceTheRamAgeHasPassed() throws Exception {
        com.graphhopper.storage.BaseGraph graph = new com.graphhopper.storage.BaseGraph.Builder(4).create();
        graph.edge(0, 1).setDistance(10);
        RemoteCellSource s = source(base);
        try (PersonalStore store = new PersonalStore(s, graph, 60_000, 400, 8)) {
            assertNotNull(store.get("uid1", "cycling_lifetime"));
            status = 404;
            long t0 = System.currentTimeMillis();
            int fromRam = 0;
            PersonalStore.Lookup l;
            do {
                l = store.get("uid1", "cycling_lifetime");
                if (l != null && l.cached) fromRam++;
                Thread.sleep(20);
            } while (l != null && System.currentTimeMillis() - t0 < 5_000);
            long ms = System.currentTimeMillis() - t0;
            assertNull(l, "no cells after the RAM age");
            assertTrue(ms < 2_000, "seen after " + ms + " ms with a 400 ms RAM age");
            assertTrue(fromRam > 3, "hits inside the age come from RAM: " + fromRam);
            assertTrue(s.diskFiles().isEmpty(), "the disk copy is gone");
            assertFalse(Files.exists(disk.resolve("uid1")), "and its uid folder");
        }
    }

    @Test
    void anExpiredCopyIsNeverServedOrRevalidated() throws IOException {
        CellDiskCache c7 = new CellDiskCache(disk, 7 * DAY, 512L << 20);
        c7.pass();
        RemoteCellSource s = new RemoteCellSource(base, "s3cret", c7, Duration.ofSeconds(2), Duration.ofSeconds(5));
        assertNotNull(s.load("uid1", "cycling_lifetime"));
        for (String f : new String[]{"cycling_lifetime.csv.gz", "cycling_lifetime.meta"})
            Files.setLastModifiedTime(disk.resolve("uid1").resolve(f), FileTime.fromMillis(System.currentTimeMillis() - 8 * DAY));
        status = 503;
        assertNull(s.load("uid1", "cycling_lifetime"), "service down and only an expired copy: plain routing");
        server.stop(0);
        assertNull(s.load("uid1", "cycling_lifetime"), "connection refused: the same");
        start();
        status = 200;
        seen.clear();
        s = new RemoteCellSource(base, "s3cret", c7, Duration.ofSeconds(2), Duration.ofSeconds(5));
        assertNotNull(s.load("uid1", "cycling_lifetime"));
        assertTrue(seen.get(0).endsWith("inm=null"), "no If-None-Match for an expired copy: " + seen.get(0));
    }

    @Test
    void theFallbackDoesNotRenewTheAge() throws IOException {
        RemoteCellSource s = source(base);
        assertNotNull(s.load("uid1", "cycling_lifetime"));
        Path meta = disk.resolve("uid1").resolve("cycling_lifetime.meta");
        FileTime old = FileTime.fromMillis(System.currentTimeMillis() - 2 * DAY);
        Files.setLastModifiedTime(meta, old);
        Files.setLastModifiedTime(disk.resolve("uid1").resolve("cycling_lifetime.csv.gz"), old);
        status = 500;
        assertNotNull(s.load("uid1", "cycling_lifetime"), "the copy is served");
        assertEquals(old.toMillis(), Files.getLastModifiedTime(meta).toMillis(), "but its age is not renewed");
        status = 200;
        assertNotNull(s.load("uid1", "cycling_lifetime")); // 304: the service confirmed it
        assertTrue(Files.getLastModifiedTime(meta).toMillis() > old.toMillis());
    }

    /** A 200 that was on its way during the delete writes the old copy back; the next RAM miss removes it. */
    @Test
    void aLateWriteIsCorrectedAtTheNextMiss() throws IOException {
        RemoteCellSource s = source(base);
        assertNotNull(s.load("uid1", "cycling_lifetime"));
        status = 404;
        assertNull(s.load("uid1", "cycling_lifetime"));
        assertTrue(cache.write("uid1", "cycling_lifetime", gzip(csv), "\"b1\""), "the late 200");
        assertNull(s.load("uid1", "cycling_lifetime"));
        assertTrue(s.diskFiles().isEmpty());
    }

    /** P3e: a failed fetch, the fallback, a failed write and a failed delete log no uid. */
    @Test
    void failuresLogNoUid() throws IOException {
        String uid = "dummyUidLog42";
        ch.qos.logback.classic.Logger root = (ch.qos.logback.classic.Logger) org.slf4j.LoggerFactory.getLogger(org.slf4j.Logger.ROOT_LOGGER_NAME);
        ch.qos.logback.core.read.ListAppender<ch.qos.logback.classic.spi.ILoggingEvent> logs = new ch.qos.logback.core.read.ListAppender<>();
        logs.start();
        root.addAppender(logs);
        ch.qos.logback.classic.Logger pkg = (ch.qos.logback.classic.Logger) org.slf4j.LoggerFactory.getLogger("com.graphhopper.trailmap.personal");
        ch.qos.logback.classic.Level level = pkg.getLevel();
        pkg.setLevel(ch.qos.logback.classic.Level.INFO);
        try {
            RemoteCellSource s = source(base);
            Files.writeString(disk.resolve(uid), "a file where the folder would go");
            assertNotNull(s.load(uid, "cycling_lifetime"), "write fails, the route still gets the cells");
            Files.delete(disk.resolve(uid));
            cache.pass(); // the recount the failed write asked for
            assertNotNull(s.load(uid, "cycling_lifetime"));
            status = 503;
            assertNotNull(s.load(uid, "cycling_lifetime"), "fallback to the copy");
            Path metaDir = disk.resolve(uid).resolve("cycling_lifetime.meta");
            Files.delete(metaDir);
            Files.createDirectories(metaDir.resolve("x"));
            status = 404;
            assertNull(s.load(uid, "cycling_lifetime"), "delete fails");
            server.stop(0);
            assertNull(s.load(uid, "other"), "fetch fails");
            assertTrue(logs.list.size() >= 5, "the capture saw the lines");
            for (ch.qos.logback.classic.spi.ILoggingEvent e : logs.list) {
                String m = e.getFormattedMessage() + (e.getThrowableProxy() == null ? "" : e.getThrowableProxy().getMessage());
                assertFalse(m.contains(uid), "uid in log: " + m);
            }
        } finally {
            pkg.setLevel(level);
            root.detachAppender(logs);
        }
    }

    @Test
    void indexListsTheSets() throws IOException {
        server.removeContext("/internal/cells");
        server.createContext("/internal/cells", ex -> {
            // the shape of activity-api.md "GraphHopper's routing sets" (0.2.7)
            byte[] b = ("{\"format\":1,\"asOf\":\"2026-10-31\",\"build\":\"x\",\"sets\":{"
                    + "\"foot_y2025\":{\"file\":\"foot_y2025.csv.gz\",\"buildId\":\"3f9c0a1b2c3d4e5f\",\"cells\":10},"
                    + "\"cycling_lifetime\":{\"file\":\"cycling_lifetime.csv.gz\",\"buildId\":\"0f9c0a1b2c3d4e5f\",\"cells\":20}}}")
                    .getBytes(StandardCharsets.UTF_8);
            ex.sendResponseHeaders(200, b.length);
            ex.getResponseBody().write(b);
            ex.close();
        });
        assertEquals(List.of("cycling_lifetime", "foot_y2025"), source(base).dataSets("uid1"));
    }
}
