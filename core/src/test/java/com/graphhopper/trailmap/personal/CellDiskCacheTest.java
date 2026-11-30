package com.graphhopper.trailmap.personal;

import ch.qos.logback.classic.spi.ILoggingEvent;
import ch.qos.logback.core.read.ListAppender;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.attribute.FileTime;
import java.nio.file.attribute.PosixFilePermissions;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * The disk cache's retention (W65, algo/personal_routing/cells_retention_proposal.md P2–P3e): the pass from start, the
 * age on read, the cap with its units, what may be deleted, the lock's touch rule, closing, and no uid in any log line.
 * Dummy uids and cells only.
 */
public class CellDiskCacheTest {

    private static final long DAY = 86_400_000L;
    private static final long MIB = 1L << 20;
    /** A uid shape that must never show up in a log line. */
    private static final String UID = "dummyUidQx7";

    @TempDir
    Path dir;

    private ListAppender<ILoggingEvent> logs;

    @BeforeEach
    void captureLogs() {
        ch.qos.logback.classic.Logger root = (ch.qos.logback.classic.Logger) org.slf4j.LoggerFactory.getLogger(org.slf4j.Logger.ROOT_LOGGER_NAME);
        logs = new ListAppender<>();
        logs.start();
        root.addAppender(logs);
        pkgLevel = pkg().getLevel();
        pkg().setLevel(ch.qos.logback.classic.Level.INFO); // the INFO lines too
    }

    private ch.qos.logback.classic.Level pkgLevel;

    private static ch.qos.logback.classic.Logger pkg() {
        return (ch.qos.logback.classic.Logger) org.slf4j.LoggerFactory.getLogger("com.graphhopper.trailmap.personal");
    }

    @AfterEach
    void releaseLogs() throws IOException {
        pkg().setLevel(pkgLevel);
        ((ch.qos.logback.classic.Logger) org.slf4j.LoggerFactory.getLogger(org.slf4j.Logger.ROOT_LOGGER_NAME)).detachAppender(logs);
        // undo any read-only folder so the temp dir can be removed
        try (java.util.stream.Stream<Path> s = Files.walk(dir)) {
            s.filter(Files::isDirectory).forEach(p -> p.toFile().setWritable(true));
        }
        for (ILoggingEvent e : logs.list) {
            String m = e.getFormattedMessage() + (e.getThrowableProxy() == null ? "" : e.getThrowableProxy().getMessage());
            assertFalse(m.contains(UID) || m.contains("uidOld") || m.contains("uidNew"), "uid in log: " + m);
        }
    }

    private Path put(String uid, String set, String etag, long ageMillis) throws IOException {
        Path u = dir.resolve(uid);
        Files.createDirectories(u);
        byte[] gz = ("x,y,rides\n1,2,3\n" + set).getBytes(StandardCharsets.UTF_8);
        Files.write(u.resolve(set + ".csv.gz"), gz);
        Files.writeString(u.resolve(set + ".meta"), etag + "\n" + gz.length + "\n");
        age(u.resolve(set + ".csv.gz"), ageMillis);
        age(u.resolve(set + ".meta"), ageMillis);
        return u;
    }

    private static void age(Path f, long ageMillis) throws IOException {
        Files.setLastModifiedTime(f, FileTime.fromMillis(System.currentTimeMillis() - ageMillis));
    }

    private static byte[] bytes(int n) {
        return new byte[n];
    }

    /** Critical (b), core part: a started cache deletes expired files and their empty folders with no request at all. */
    @Test
    void startDeletesExpiredFilesAndEmptyFoldersWithoutAnyRequest() throws Exception {
        put(UID, "old", "\"e1\"", 8 * DAY);
        put("uidOld", "old", "\"e1\"", 8 * DAY);
        put("uidNew", "fresh", "\"e2\"", 1 * DAY);
        Files.writeString(dir.resolve(UID).resolve("old.csv.gz12345.tmp"), "leftover");
        age(dir.resolve(UID).resolve("old.csv.gz12345.tmp"), 8 * DAY);
        try (CellDiskCache c = new CellDiskCache(dir, 7 * DAY, 512 * MIB)) {
            c.start();
            long deadline = System.currentTimeMillis() + 5_000;
            while (Files.exists(dir.resolve(UID)) && System.currentTimeMillis() < deadline)
                Thread.onSpinWait();
            assertFalse(Files.exists(dir.resolve(UID)), "expired files and the emptied folder go at start");
            assertFalse(Files.exists(dir.resolve("uidOld")));
            assertTrue(Files.exists(dir.resolve("uidNew").resolve("fresh.csv.gz")), "fresh files stay");
            assertTrue(Files.exists(dir.resolve("uidNew").resolve("fresh.meta")));
        }
    }

    @Test
    void readRefusesAnExpiredOrFutureCopyEvenIfNotYetSwept() throws IOException {
        CellDiskCache c = new CellDiskCache(dir, 7 * DAY, 512 * MIB);
        put(UID, "a", "\"e1\"", 6 * DAY);
        assertNotNull(c.read(UID, "a"));
        age(dir.resolve(UID).resolve("a.meta"), 7 * DAY + 60_000); // the pair's age is its older file's
        assertNull(c.read(UID, "a"), "older half expired: absent");
        put(UID, "b", "\"e1\"", -10 * 60_000L); // mtime 10 min in the future
        assertNull(c.read(UID, "b"), "a future mtime counts as expired");
    }

    /** A cache whose total is known (as after its first pass at start). */
    private CellDiskCache counted(long ageMillis, long cap) {
        CellDiskCache c = new CellDiskCache(dir, ageMillis, cap);
        c.pass();
        return c;
    }

    @Test
    void touchRenewsOnlyTheConfirmedEtag() throws IOException {
        CellDiskCache c = counted(7 * DAY, 512 * MIB);
        assertTrue(c.write(UID, "a", bytes(10), "\"e1\""));
        // a concurrent 200 replaced the pair with e2 before the 304 for e1 is handled
        assertTrue(c.write(UID, "a", bytes(11), "\"e2\""));
        age(dir.resolve(UID).resolve("a.csv.gz"), 3 * DAY);
        age(dir.resolve(UID).resolve("a.meta"), 3 * DAY);
        long before = Files.getLastModifiedTime(dir.resolve(UID).resolve("a.meta")).toMillis();
        c.touch(UID, "a", "\"e1\"");
        assertEquals(before, Files.getLastModifiedTime(dir.resolve(UID).resolve("a.meta")).toMillis(), "other ETag: untouched");
        c.touch(UID, "a", "\"e2\"");
        assertTrue(Files.getLastModifiedTime(dir.resolve(UID).resolve("a.meta")).toMillis() > before, "same ETag: renewed");
    }

    @Test
    void deleteRemovesTheEmptiedUidFolderOnly() throws IOException {
        CellDiskCache c = counted(7 * DAY, 512 * MIB);
        c.write(UID, "a", bytes(10), "\"e1\"");
        c.write(UID, "b", bytes(10), "\"e1\"");
        c.delete(UID, "a");
        assertTrue(Files.isDirectory(dir.resolve(UID)), "another set still there");
        c.delete(UID, "b");
        assertFalse(Files.exists(dir.resolve(UID)));
    }

    /** Only the cache's own names, two levels deep, never through links; odd names and other files stay. */
    @Test
    void otherFilesDepthsLinksAndOddNamesAreLeftAlone() throws IOException {
        Path outside = Files.createTempDirectory("cells-outside");
        try {
            Path victim = outside.resolve("victim.csv.gz");
            Files.writeString(victim, "keep");
            age(victim, 400 * DAY);
            put(UID, "a", "\"e1\"", 400 * DAY);
            Files.writeString(dir.resolve(UID).resolve("notes.txt"), "keep");
            age(dir.resolve(UID).resolve("notes.txt"), 400 * DAY);
            Path deep = Files.createDirectories(dir.resolve(UID).resolve("sub"));
            Files.writeString(deep.resolve("x.csv.gz"), "keep");
            age(deep.resolve("x.csv.gz"), 400 * DAY);
            Files.writeString(dir.resolve("top.csv.gz"), "keep");
            age(dir.resolve("top.csv.gz"), 400 * DAY);
            Files.createDirectories(dir.resolve("odd.name"));
            Files.createDirectories(dir.resolve("emptyUid"));
            Files.createSymbolicLink(dir.resolve("linkUid"), outside);
            Files.createDirectories(dir.resolve("uidLinks"));
            Files.createSymbolicLink(dir.resolve("uidLinks").resolve("l.csv.gz"), victim);

            CellDiskCache c = new CellDiskCache(dir, 7 * DAY, 512 * MIB);
            c.pass();
            assertFalse(Files.exists(dir.resolve(UID).resolve("a.csv.gz")));
            assertFalse(Files.exists(dir.resolve(UID).resolve("a.meta")));
            assertTrue(Files.exists(dir.resolve(UID).resolve("notes.txt")));
            assertTrue(Files.exists(deep.resolve("x.csv.gz")), "three levels deep: not ours");
            assertTrue(Files.exists(dir.resolve("top.csv.gz")), "one level deep: not ours");
            assertTrue(Files.isDirectory(dir.resolve("odd.name")), "not uid-shaped: stays");
            assertFalse(Files.exists(dir.resolve("emptyUid")), "an empty uid folder goes");
            assertTrue(Files.isSymbolicLink(dir.resolve("linkUid")), "a link is not followed or removed");
            assertTrue(Files.isSymbolicLink(dir.resolve("uidLinks").resolve("l.csv.gz")));
            assertTrue(Files.exists(victim), "nothing outside through a link");
        } finally {
            try (java.util.stream.Stream<Path> s = Files.walk(outside)) {
                s.sorted(java.util.Comparator.reverseOrder()).forEach(p -> p.toFile().delete());
            }
        }
    }

    /** An oversized directory shrinks at the first pass, without any write; least recently confirmed first. */
    @Test
    void oversizedDirectoryIsTrimmedAtStartOldestFirst() throws IOException {
        // 10 users × one 4 KiB-ish pair = 10 × (4 + 4 + 4 folder) KiB = 120 KiB; cap 64 KiB
        for (int i = 0; i < 10; i++)
            put("u" + i, "a", "\"e\"", (10 - i) * 60_000L); // u0 oldest
        CellDiskCache c = new CellDiskCache(dir, 7 * DAY, 64 * 1024);
        c.pass();
        assertTrue(c.total() <= 64 * 1024, "total " + c.total());
        assertEquals(c.total(), recount(c), "the kept total is what is there");
        assertFalse(Files.exists(dir.resolve("u0")), "oldest goes first");
        assertTrue(Files.exists(dir.resolve("u9")), "newest stays");
    }

    /**
     * With the old pair counted, the total never goes above the cap; a write that doesn't fit isn't kept and the thread
     * trims (half pairs and leftovers are evictable units, oldest first), so the next one fits.
     */
    @Test
    void writesStayWithinTheCapAndEvictHalfPairsAndLeftovers() throws Exception {
        long cap = 64 * 1024;
        Files.createDirectories(dir.resolve("uH"));
        Files.write(dir.resolve("uH").resolve("half.csv.gz"), bytes(5000)); // a half pair
        age(dir.resolve("uH").resolve("half.csv.gz"), 5 * DAY);
        Files.write(dir.resolve("uH").resolve("half.meta123.tmp"), bytes(5000)); // a leftover
        age(dir.resolve("uH").resolve("half.meta123.tmp"), 6 * DAY);
        try (CellDiskCache c = new CellDiskCache(dir, 7 * DAY, cap)) {
            c.start();
            int refused = 0;
            for (int i = 0; i < 20; i++) {
                refused += writeEventually(c, "s" + i, 3000, "\"e" + i + "\"");
                assertTrue(c.total() <= cap, "after write " + i + ": " + c.total());
                assertEquals(c.total(), recount(c), "after write " + i);
                // replacing the same set: the old pair counted until it is gone
                refused += writeEventually(c, "s" + i, 3500, "\"f" + i + "\"");
                assertTrue(c.total() <= cap);
            }
            assertTrue(refused > 0, "the cap was reached");
            assertFalse(Files.exists(dir.resolve("uH")), "the half pair and the leftover went first (oldest)");
            assertNotNull(c.read(UID, "s19"), "the newest copy is kept");
        }
    }

    /** Writes until kept (the thread counts or trims in between); returns how many tries were refused. */
    private static int writeEventually(CellDiskCache c, String set, int size, String etag) throws InterruptedException {
        long t0 = System.currentTimeMillis();
        int refused = 0;
        while (!c.write(UID, set, bytes(size), etag)) {
            refused++;
            assertTrue(System.currentTimeMillis() - t0 < 5_000, set + " never kept");
            Thread.sleep(5);
        }
        return refused;
    }

    @Test
    void aCopyLargerThanTheCapIsNotKept() {
        CellDiskCache c = counted(7 * DAY, 64 * 1024);
        assertFalse(c.write(UID, "big", bytes(70 * 1024), "\"e\""));
        assertFalse(Files.exists(dir.resolve(UID)));
    }

    /** A file that can't be deleted keeps counting; if nothing else fits, the copy isn't kept; nothing throws. */
    @Test
    void anUndeletableFileKeepsCountingAndTheWriteIsNotKept() throws IOException {
        long cap = 32 * 1024;
        CellDiskCache c = new CellDiskCache(dir, 7 * DAY, cap);
        Path stuck = put("uStuck", "a", "\"e\"", 2 * DAY);
        Files.write(stuck.resolve("a.csv.gz"), bytes(24 * 1024));
        Files.writeString(stuck.resolve("a.meta"), "\"e\"\n" + (24 * 1024) + "\n");
        age(stuck.resolve("a.csv.gz"), 2 * DAY);
        age(stuck.resolve("a.meta"), 2 * DAY);
        Files.setPosixFilePermissions(stuck, PosixFilePermissions.fromString("r-xr-xr-x"));
        c.pass();
        // 24 + 4 + 4 (folder) = 32 KiB that can't be deleted: nothing else fits
        assertEquals(cap, c.total());
        assertFalse(c.write(UID, "a", bytes(100), "\"e1\""));
        assertFalse(Files.exists(dir.resolve(UID).resolve("a.csv.gz")));
        c.pass(cap - 12 * 1024); // the pass that write asked for: a failed delete is a WARN with counts, never an exception
        assertEquals(cap, c.total(), "the undeletable files keep counting");
        assertTrue(Files.exists(stuck.resolve("a.csv.gz")));
        assertFalse(c.write(UID, "a", bytes(100), "\"e1\""), "still no room");
        assertTrue(logs.list.stream().anyMatch(e -> e.getFormattedMessage().contains("could not be read or deleted")));
    }

    /** C3: the total starts unknown; no copy is kept until a pass has counted it, and again after an I/O error. */
    @Test
    void noCopyIsKeptUntilThePassHasCounted() throws IOException {
        for (int i = 0; i < 6; i++)
            put("u" + i, "a", "\"e\"", (10 - i) * 60_000L);
        CellDiskCache c = new CellDiskCache(dir, 7 * DAY, 128 * 1024);
        assertEquals(-1, c.total(), "unknown before the first pass");
        assertFalse(c.write(UID, "n", bytes(10), "\"e\""), "not kept against an unknown total");
        assertFalse(Files.exists(dir.resolve(UID)));
        c.pass();
        assertEquals(6 * 12 * 1024, c.total());
        assertTrue(c.write(UID, "n", bytes(10), "\"e\""));
        assertEquals(recount(c), c.total());
        forceUnknown(c);
        assertFalse(c.write(UID, "m", bytes(10), "\"e\""), "unknown again after an I/O error");
    }

    /**
     * Review C1: a new copy that is not kept (total unknown, at the cap, larger than the cap) deletes the old pair the
     * service just superseded, so the fallback can't serve it later.
     */
    @Test
    void aRefusedWriteDeletesTheSupersededPair() throws IOException {
        // total unknown
        CellDiskCache c = counted(7 * DAY, 64 * 1024);
        assertTrue(c.write(UID, "a", bytes(100), "\"old\""));
        forceUnknown(c);
        assertFalse(c.write(UID, "a", bytes(100), "\"new\""));
        assertNull(c.read(UID, "a"), "unknown total: the superseded pair is gone");
        assertFalse(Files.exists(dir.resolve(UID)), "and its emptied folder");

        // at the cap: 2 × 12 KiB of other users + the old pair (12 KiB) leaves no room for a 30 KiB copy
        c = counted(7 * DAY, 64 * 1024);
        assertTrue(c.write("uOther1", "x", bytes(100), "\"e\""));
        assertTrue(c.write("uOther2", "x", bytes(100), "\"e\""));
        assertTrue(c.write(UID, "a", bytes(100), "\"old\""));
        long before = c.total();
        assertFalse(c.write(UID, "a", bytes(30 * 1024), "\"new\""));
        assertNull(c.read(UID, "a"), "at the cap: the superseded pair is gone");
        assertEquals(before - 3 * CellDiskCache.BLOCK, c.total(), "its pair and folder are no longer counted");
        assertEquals(recount(c), c.total());
        assertNotNull(c.read("uOther1", "x"), "other users' copies stay");

        // larger than the cap
        assertTrue(c.write(UID, "b", bytes(100), "\"old\""));
        assertFalse(c.write(UID, "b", bytes(70 * 1024), "\"new\""));
        assertNull(c.read(UID, "b"), "too large: the superseded pair is gone");
    }

    /** C2: after close every operation is a miss or a no-op. */
    @Test
    void aClosedCacheDoesNothing() throws IOException {
        CellDiskCache c = counted(7 * DAY, 512 * MIB);
        c.write(UID, "a", bytes(10), "\"e\"");
        c.close();
        assertNull(c.read(UID, "a"));
        assertFalse(c.write(UID, "b", bytes(10), "\"e\""));
        c.delete(UID, "a");
        c.pass();
        assertTrue(Files.exists(dir.resolve(UID).resolve("a.csv.gz")), "a closed cache deletes nothing");
        assertFalse(Files.exists(dir.resolve(UID).resolve("b.csv.gz")));
        c.start();
        assertTrue(c.isClosed());
    }

    /** Failed write and failed delete log no uid (checked for every test in releaseLogs). */
    @Test
    void failedWriteAndDeleteLogNoUid() throws IOException {
        CellDiskCache c = counted(7 * DAY, 512 * MIB);
        Files.writeString(dir.resolve(UID), "a file where the uid folder would go");
        assertFalse(c.write(UID, "a", bytes(10), "\"e\""));
        Files.delete(dir.resolve(UID));
        Path meta = Files.createDirectories(dir.resolve(UID).resolve("a.meta")); // a folder that can't be deleted as a file
        Files.writeString(meta.resolve("x"), "x");
        c.delete(UID, "a");
        assertTrue(logs.list.stream().anyMatch(e -> e.getFormattedMessage().contains("could not keep")));
        assertTrue(logs.list.stream().anyMatch(e -> e.getFormattedMessage().contains("could not delete")));
    }

    /**
     * A full cache of small sets (16,000 sets, 32,000 files): a scan takes longer than the proposal's 200 ms for a
     * request (measured ~0.3 s), which is why scans run only on the cache's thread; a write with a known total scans
     * nothing and stays fast.
     */
    @Test
    void scanTimeForAFullCacheOfSmallSets() throws IOException {
        int users = 2_000, sets = 8;
        for (int u = 0; u < users; u++) {
            Path d = Files.createDirectories(dir.resolve("u" + u));
            for (int s = 0; s < sets; s++) {
                Files.write(d.resolve("s" + s + ".csv.gz"), bytes(10));
                Files.writeString(d.resolve("s" + s + ".meta"), "\"e\"\n10\n");
            }
        }
        CellDiskCache c = new CellDiskCache(dir, 7 * DAY, 10_240 * MIB);
        List<Long> passMs = new ArrayList<>(), writeMs = new ArrayList<>();
        for (int i = 0; i < 3; i++) {
            long t0 = System.nanoTime();
            c.pass();
            passMs.add((System.nanoTime() - t0) / 1_000_000);
            t0 = System.nanoTime();
            assertTrue(c.write(UID, "n" + i, bytes(10), "\"e\""));
            writeMs.add((System.nanoTime() - t0) / 1_000_000);
        }
        System.out.println("CellDiskCacheTest 32,000 files: pass ms " + passMs + ", write ms " + writeMs);
        assertEquals(users * (BLOCKS_PER_USER(sets)) + 3 * 2 * CellDiskCache.BLOCK + CellDiskCache.BLOCK, c.total());
        assertTrue(writeMs.stream().min(Long::compare).orElseThrow() < 50, "a write scans nothing: " + writeMs);
    }

    private static long BLOCKS_PER_USER(int sets) {
        return (2L * sets + 1) * CellDiskCache.BLOCK;
    }

    private static void forceUnknown(CellDiskCache c) throws IOException {
        // an I/O error marks the total unknown: delete a set whose meta is a non-empty folder
        Path d = c.dir().resolve("uForce");
        Path m = Files.createDirectories(d.resolve("x.meta"));
        Files.writeString(m.resolve("y"), "y");
        c.delete("uForce", "x");
        assertEquals(-1, c.total());
        Files.delete(m.resolve("y"));
        Files.delete(m);
        Files.delete(d);
    }

    /** What a fresh cache counts for the same directory (nothing in these tests is expired, so its pass deletes nothing). */
    private static long recount(CellDiskCache c) {
        CellDiskCache fresh = new CellDiskCache(c.dir(), c.maxAgeMillis(), Long.MAX_VALUE / 4);
        fresh.pass();
        return fresh.total();
    }
}
