/*
 * Trailmap - Personal routing
 */
package com.graphhopper.trailmap.personal;

import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.nio.file.attribute.BasicFileAttributes;
import java.nio.file.attribute.FileTime;
import java.util.*;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The disk copies of users' cell data sets that {@link RemoteCellSource} keeps: {@code <dir>/<uid>/<set>.csv.gz} plus
 * {@code <set>.meta} (ETag and size).
 *
 * <p>Retention (W65, algo/personal_routing/cells_retention_proposal.md): a copy is served only while its older file is
 * younger than {@code maxAgeMillis} (an mtime in the future counts as expired); its mtime is renewed only when the
 * activity service confirms it (a 304 for the same ETag, or a 200). The cache's own daemon thread makes a pass at
 * {@link #start} and then every hour, whether or not anyone routes: expired files go first, then the oldest units until
 * the total is within {@code capBytes}, then empty uid folders. Writes also keep the total within the cap.
 *
 * <p>Only these are counted, evicted or deleted, exactly two levels deep and never through a link:
 * {@code <uid>/<set>.csv.gz}, {@code <uid>/<set>.meta}, their {@code .tmp} leftovers, and empty uid-shaped folders.
 * Anything else in the directory is left alone.
 *
 * <p>Size: each counted file rounded up to 4 KiB, plus 4 KiB per uid folder; an application estimate per process, not a
 * file-system guarantee. The total is kept in memory, so a write scans nothing. It starts unknown and becomes unknown
 * after any I/O error; only a pass counts it. A scan of a full cache of small sets takes longer than a request should
 * wait (about 0.3 s for 32,000 files, measured in CellDiskCacheTest), so scans run only on the cache's thread: a write
 * while the total is unknown, or one that doesn't fit with the old pair still counted, is not kept and asks the thread
 * for a pass that recounts and trims to 90 % of the cap (or lower, so that copy fits next time).
 *
 * <p>One lock (this object) covers each whole operation (read of a pair, write of both files, touch, delete, eviction,
 * a pass); no network call and no parsing happen inside it. {@link #close} takes the lock, so an operation in progress
 * ends first; afterwards every operation is a miss or a no-op.
 *
 * <p>Logs carry counts and exception class names only, never a uid or a path below the directory.
 */
public final class CellDiskCache implements AutoCloseable {

    private static final Logger LOGGER = LoggerFactory.getLogger(CellDiskCache.class);
    /** The same names {@link RemoteCellSource} accepts. */
    static final Pattern UID = Pattern.compile("[A-Za-z0-9_-]{1,128}");
    static final Pattern SET = Pattern.compile("[A-Za-z0-9_-]{1,64}");
    /** {@code <set>.csv.gz} and {@code <set>.meta}. */
    private static final Pattern FILE = Pattern.compile("([A-Za-z0-9_-]{1,64})\\.(csv\\.gz|meta)");
    /** The temporary files of {@link #moveIn}: {@code Files.createTempFile(dir, "<set>.csv.gz", ".tmp")}. */
    private static final Pattern TMP = Pattern.compile("([A-Za-z0-9_-]{1,64})\\.(csv\\.gz|meta)[0-9]{1,20}\\.tmp");
    static final long BLOCK = 4096;
    static final long PASS_EVERY_MS = 60 * 60_000L;

    private final Path dir;
    private final long maxAgeMillis;
    private final long capBytes;
    private final long passEveryMillis;
    /** Counted bytes, or -1 while unknown. */
    private long total = -1;
    /** The target of an extra pass a write asked for; MAX_VALUE = none. */
    private long pendingTarget = Long.MAX_VALUE;
    private boolean closed;
    private ScheduledExecutorService thread;

    public CellDiskCache(Path dir, long maxAgeMillis, long capBytes) {
        this(dir, maxAgeMillis, capBytes, PASS_EVERY_MS);
    }

    CellDiskCache(Path dir, long maxAgeMillis, long capBytes, long passEveryMillis) {
        this.dir = dir.toAbsolutePath().normalize();
        this.maxAgeMillis = maxAgeMillis;
        this.capBytes = capBytes;
        this.passEveryMillis = passEveryMillis;
    }

    public Path dir() {
        return dir;
    }

    public long maxAgeMillis() {
        return maxAgeMillis;
    }

    public long capBytes() {
        return capBytes;
    }

    /** Starts the background pass: the first one now, then every hour. Once; never after {@link #close}. */
    public synchronized void start() {
        if (closed || thread != null) return;
        thread = Executors.newSingleThreadScheduledExecutor(r -> {
            Thread t = new Thread(r, "personal-cells-disk");
            t.setDaemon(true);
            return t;
        });
        thread.scheduleWithFixedDelay(this::passSafely, 0, passEveryMillis, TimeUnit.MILLISECONDS);
    }

    /** Waits for an operation in progress, then makes every later one a miss or a no-op, and stops the thread. */
    @Override
    public void close() {
        ScheduledExecutorService t;
        synchronized (this) {
            closed = true;
            t = thread;
            thread = null;
        }
        if (t != null) t.shutdownNow();
    }

    public synchronized boolean isClosed() {
        return closed;
    }

    /** One pair as read from disk; parsed by the caller, outside the lock. */
    public static final class Raw {
        public final String etag;
        public final byte[] gz;

        Raw(String etag, byte[] gz) {
            this.etag = etag;
            this.gz = gz;
        }
    }

    /** The pair if both files are there, unexpired, and the size matches the meta; else null. */
    public synchronized Raw read(String uid, String set) {
        if (closed || !valid(uid, set)) return null;
        Path gz = gzOf(uid, set), meta = metaOf(uid, set);
        try {
            if (!regular(gz) || !regular(meta)) return null;
            long age = Math.min(mtime(gz), mtime(meta));
            if (expired(age, System.currentTimeMillis())) return null;
            List<String> m = Files.readAllLines(meta, StandardCharsets.UTF_8);
            if (m.size() < 2 || m.get(0).isEmpty()) return null;
            byte[] bytes = Files.readAllBytes(gz);
            if (bytes.length != Long.parseLong(m.get(1).trim())) return null; // the other half of a concurrent write
            return new Raw(m.get(0), bytes);
        } catch (IOException | RuntimeException e) {
            LOGGER.warn("personal: ignoring a broken disk copy of {} ({})", set, e.getClass().getSimpleName());
            return null;
        }
    }

    /**
     * Keeps the pair if the known total plus the new pair, with the old pair still counted, is within the cap. Otherwise
     * (or while the total is unknown) the copy is not kept and the thread is asked for a pass. Returns whether it was
     * kept; a failure is one WARN and the route goes on with the set just loaded.
     *
     * <p>Whenever the new copy is not kept, the old pair is deleted: the service has just superseded it, and the
     * fallback must not serve it (a deleted ride's cells would come back while the service is down).
     */
    public synchronized boolean write(String uid, String set, byte[] gz, String etag) {
        if (closed || !valid(uid, set) || etag == null || etag.isEmpty()) return false;
        byte[] meta = (etag + "\n" + gz.length + "\n").getBytes(StandardCharsets.UTF_8);
        long need = blocks(gz.length) + blocks(meta.length) + BLOCK; // the folder counted as new: an upper bound
        try {
            if (need > capBytes) {
                delete(uid, set);
                LOGGER.warn("personal: a disk copy of {} is larger than the cap; not kept", set);
                return false;
            }
            if (total < 0 || total + need > capBytes) {
                delete(uid, set);
                boolean unknown = total < 0;
                requestPass(Math.min(capBytes - capBytes / 10, capBytes - need));
                LOGGER.info("personal: a disk copy of {} not kept now: the cells disk cache is {}", set,
                        unknown ? "being counted" : "at its cap and being trimmed");
                return false;
            }
            Path userDir = dir.resolve(uid);
            Path gzPath = gzOf(uid, set), metaPath = metaOf(uid, set);
            boolean dirExisted = Files.isDirectory(userDir, LinkOption.NOFOLLOW_LINKS);
            long old = counted(gzPath) + counted(metaPath);
            Files.createDirectories(userDir);
            moveIn(userDir, gz, gzPath);
            moveIn(userDir, meta, metaPath);
            total += blocks(gz.length) + blocks(meta.length) + (dirExisted ? 0 : BLOCK) - old;
            return true;
        } catch (IOException | RuntimeException e) {
            total = -1;
            LOGGER.warn("personal: could not keep a disk copy of {} ({})", set, e.getClass().getSimpleName());
            delete(uid, set); // the old pair, or a mix of old and new files
            return false;
        }
    }

    /** Renews the pair's age, only if its meta still holds the ETag the service just confirmed. */
    public synchronized void touch(String uid, String set, String etag) {
        if (closed || !valid(uid, set)) return;
        Path gz = gzOf(uid, set), meta = metaOf(uid, set);
        try {
            if (!regular(gz) || !regular(meta)) return;
            List<String> m = Files.readAllLines(meta, StandardCharsets.UTF_8);
            if (m.isEmpty() || !m.get(0).equals(etag)) return; // replaced meanwhile: that copy keeps its own age
            FileTime now = FileTime.fromMillis(System.currentTimeMillis());
            Files.setLastModifiedTime(gz, now);
            Files.setLastModifiedTime(meta, now);
        } catch (IOException | RuntimeException e) {
            // only the age is affected
        }
    }

    /** Deletes the pair (and the uid folder if that leaves it empty). */
    public synchronized void delete(String uid, String set) {
        if (closed || !valid(uid, set)) return;
        try {
            long gone = counted(metaOf(uid, set)) + counted(gzOf(uid, set));
            Files.deleteIfExists(metaOf(uid, set));
            Files.deleteIfExists(gzOf(uid, set));
            if (total >= 0) total -= gone;
            if (removeIfEmpty(dir.resolve(uid)) && total >= 0) total -= BLOCK; // the folder is counted too
        } catch (IOException | RuntimeException e) {
            total = -1;
            LOGGER.warn("personal: could not delete a disk copy of {} ({})", set, e.getClass().getSimpleName());
        }
    }

    /** Asks the thread for one extra pass down to {@code target} (the lowest asked for wins); none while not started. */
    private void requestPass(long target) {
        boolean queue = pendingTarget == Long.MAX_VALUE;
        pendingTarget = Math.min(pendingTarget, target);
        if (queue && thread != null) {
            try {
                thread.execute(this::requestedPassSafely);
            } catch (RuntimeException e) {
                pendingTarget = Long.MAX_VALUE; // shutting down
            }
        }
    }

    private void requestedPassSafely() {
        try {
            long target;
            synchronized (this) {
                target = pendingTarget;
                pendingTarget = Long.MAX_VALUE;
            }
            if (target != Long.MAX_VALUE) pass(target);
        } catch (Throwable t) {
            LOGGER.warn("personal: cells disk pass failed ({})", t.getClass().getSimpleName());
        }
    }

    private void passSafely() {
        try {
            pass();
        } catch (Throwable t) {
            LOGGER.warn("personal: cells disk pass failed ({})", t.getClass().getSimpleName());
        }
    }

    /** The hourly pass: down to the cap. */
    void pass() {
        pass(capBytes);
    }

    /** Expired units, then the oldest until the total is at most {@code target}, then empty uid folders; recounts. */
    synchronized void pass(long target) {
        if (closed) return;
        if (!Files.isDirectory(dir, LinkOption.NOFOLLOW_LINKS)) {
            total = Files.exists(dir, LinkOption.NOFOLLOW_LINKS) ? -1 : 0; // missing: tried again at the next pass
            return;
        }
        long now = System.currentTimeMillis();
        Scan s = scan();
        int expired = 0, overCap = 0, failed = s.failed;
        List<Unit> left = new ArrayList<>();
        for (Unit u : s.units) {
            if (expired(u.age, now)) {
                int[] r = deleteUnit(u);
                expired += r[0];
                failed += r[1];
                if (r[1] > 0) left.add(u.remaining());
            } else {
                left.add(u);
            }
        }
        long t = s.folderBytes;
        for (Unit u : left) t += u.bytes;
        if (t > target) {
            left.sort(Comparator.comparingLong(u -> u.age));
            List<Unit> kept = new ArrayList<>();
            for (Unit u : left) {
                if (t <= target) {
                    kept.add(u);
                    continue;
                }
                int[] r = deleteUnit(u);
                overCap += r[0];
                failed += r[1];
                Unit rest = u.remaining();
                t -= u.bytes - rest.bytes;
                if (rest.bytes > 0) kept.add(rest);
            }
            left = kept;
        }
        int folders = 0;
        for (Path f : s.folders) {
            if (removeIfEmpty(f)) {
                folders++;
                t -= BLOCK;
            }
        }
        total = s.failed > 0 ? -1 : t; // a folder that could not be listed leaves the total unknown
        if (failed > 0)
            LOGGER.warn("personal: cells disk pass: {} files or folders could not be read or deleted", failed);
        if (expired + overCap + folders > 0)
            LOGGER.info("personal: cells disk pass: deleted {} expired and {} over-the-cap files, {} empty folders; {} units, {} KiB kept",
                    expired, overCap, folders, left.size(), Math.max(0, t) / 1024);
    }

    // --- the scan ---

    /** A full pair, a half pair or one temporary file. */
    private static final class Unit {
        final Path folder;
        final List<Path> files = new ArrayList<>();
        final List<Long> sizes = new ArrayList<>();
        long bytes;
        /** The older file's mtime: when the service last confirmed it. */
        long age = Long.MAX_VALUE;

        Unit(Path folder) {
            this.folder = folder;
        }

        void add(Path f, long size, long mtime) {
            files.add(f);
            sizes.add(size);
            bytes += blocks(size);
            age = Math.min(age, mtime);
        }

        /** The files deleteUnit could not delete (still counted). */
        Unit remaining() {
            Unit r = new Unit(folder);
            for (int i = 0; i < files.size(); i++)
                if (Files.exists(files.get(i), LinkOption.NOFOLLOW_LINKS)) r.add(files.get(i), sizes.get(i), age);
            return r;
        }
    }

    private static final class Scan {
        final List<Unit> units = new ArrayList<>();
        final List<Path> folders = new ArrayList<>();
        long folderBytes;
        int failed;
    }

    private Scan scan() {
        Scan s = new Scan();
        List<Path> userDirs = new ArrayList<>();
        try (DirectoryStream<Path> ds = Files.newDirectoryStream(dir)) {
            for (Path p : ds)
                if (UID.matcher(p.getFileName().toString()).matches() && Files.isDirectory(p, LinkOption.NOFOLLOW_LINKS))
                    userDirs.add(p);
        } catch (IOException | DirectoryIteratorException e) {
            s.failed++;
            return s;
        }
        for (Path ud : userDirs) {
            s.folders.add(ud);
            s.folderBytes += BLOCK;
            Map<String, Unit> pairs = new LinkedHashMap<>();
            try (DirectoryStream<Path> ds = Files.newDirectoryStream(ud)) {
                for (Path f : ds) {
                    String n = f.getFileName().toString();
                    Matcher file = FILE.matcher(n);
                    boolean isFile = file.matches();
                    boolean isTmp = !isFile && TMP.matcher(n).matches();
                    if (!isFile && !isTmp) continue;
                    BasicFileAttributes a;
                    try {
                        a = Files.readAttributes(f, BasicFileAttributes.class, LinkOption.NOFOLLOW_LINKS);
                    } catch (IOException e) {
                        s.failed++;
                        continue;
                    }
                    if (!a.isRegularFile()) continue;
                    Unit u = isTmp ? new Unit(ud) : pairs.computeIfAbsent(file.group(1), k -> new Unit(ud));
                    u.add(f, a.size(), a.lastModifiedTime().toMillis());
                    if (isTmp) s.units.add(u);
                }
            } catch (IOException | DirectoryIteratorException e) {
                s.failed++;
            }
            s.units.addAll(pairs.values());
        }
        return s;
    }

    /** {deleted, failed}. */
    private static int[] deleteUnit(Unit u) {
        int deleted = 0, failed = 0;
        for (Path f : u.files) {
            try {
                if (Files.deleteIfExists(f)) deleted++;
            } catch (IOException e) {
                failed++;
            }
        }
        return new int[]{deleted, failed};
    }

    /** Removes a uid folder that holds nothing; true if it did. */
    private static boolean removeIfEmpty(Path folder) {
        try {
            if (!Files.isDirectory(folder, LinkOption.NOFOLLOW_LINKS)) return false;
            try (DirectoryStream<Path> ds = Files.newDirectoryStream(folder)) {
                if (ds.iterator().hasNext()) return false;
            }
            Files.delete(folder);
            return true;
        } catch (IOException | DirectoryIteratorException e) {
            return false; // not empty after all, or not deletable: the next pass tries again
        }
    }

    // --- helpers ---

    private boolean expired(long mtime, long now) {
        return now - mtime > maxAgeMillis || mtime > now + 1_000; // a future mtime (beyond clock rounding) is expired
    }

    static long blocks(long size) {
        return Math.max(1, (size + BLOCK - 1) / BLOCK) * BLOCK;
    }

    private static long counted(Path f) throws IOException {
        if (!Files.isRegularFile(f, LinkOption.NOFOLLOW_LINKS)) return 0;
        return blocks(Files.size(f));
    }

    private static boolean regular(Path f) {
        return Files.isRegularFile(f, LinkOption.NOFOLLOW_LINKS);
    }

    private static long mtime(Path f) throws IOException {
        return Files.getLastModifiedTime(f, LinkOption.NOFOLLOW_LINKS).toMillis();
    }

    private static boolean valid(String uid, String set) {
        return uid != null && set != null && UID.matcher(uid).matches() && SET.matcher(set).matches();
    }

    private Path gzOf(String uid, String set) {
        return dir.resolve(uid).resolve(set + ".csv.gz");
    }

    private Path metaOf(String uid, String set) {
        return dir.resolve(uid).resolve(set + ".meta");
    }

    private static void moveIn(Path dir, byte[] bytes, Path target) throws IOException {
        Path tmp = Files.createTempFile(dir, target.getFileName().toString(), ".tmp");
        try {
            Files.write(tmp, bytes);
            Files.move(tmp, target, StandardCopyOption.REPLACE_EXISTING, StandardCopyOption.ATOMIC_MOVE);
        } finally {
            Files.deleteIfExists(tmp);
        }
    }

    // for tests

    synchronized long total() {
        return total;
    }

    List<Path> files() throws IOException {
        List<Path> out = new ArrayList<>();
        if (!Files.isDirectory(dir)) return out;
        try (java.util.stream.Stream<Path> s = Files.walk(dir)) {
            s.filter(Files::isRegularFile).forEach(out::add);
        }
        return out;
    }
}
