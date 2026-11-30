/*
 * Trailmap - Personal routing
 */
package com.graphhopper.trailmap.personal;

import com.fasterxml.jackson.databind.ObjectMapper;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.Reader;
import java.net.URI;
import java.net.URLEncoder;
import java.net.http.HttpClient;
import java.net.http.HttpRequest;
import java.net.http.HttpResponse;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.time.Duration;
import java.util.ArrayList;
import java.util.List;
import java.util.TreeSet;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.TimeoutException;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.regex.Pattern;
import java.util.zip.GZIPInputStream;
import java.util.zip.GZIPOutputStream;

/**
 * Data sets fetched from the activity service, with a disk copy.
 *
 * <p>{@code GET {source}/{uid}/{set}} returns the set as gzipped CSV (the {@link PersonalCells} format) with an
 * {@code ETag}; 304 for a matching {@code If-None-Match}; 204 when the user has no cells; 404 for an unknown set.
 * {@code GET {source}/{uid}} returns the user's index ({@code sets}). Every call carries the shared secret.
 *
 * <p>The disk copy ({@link CellDiskCache}) lets a returning user cost a 304 instead of a download, and keeps routing
 * personal while the activity service is down, for at most the cache's age. The disk may be node-local and briefly
 * shared by two server processes, so every file is written to a temporary file and renamed, and a copy is used only
 * when its size matches its meta and it parses. The cache's own thread deletes expired copies.
 *
 * <p>{@link PersonalStore} calls {@link #load} only when the set is not in memory, so a user who keeps routing is
 * served from memory and revalidated after the store has dropped them (a few idle minutes, or the entry's maximum age).
 */
public final class RemoteCellSource implements PersonalCellSource {

    private static final Logger LOGGER = LoggerFactory.getLogger(RemoteCellSource.class);
    private static final ObjectMapper JSON = new ObjectMapper();
    private static final Pattern UID = CellDiskCache.UID;
    /** Data set names become file names in the user's disk folder, so nothing that could leave it. */
    private static final Pattern SET = CellDiskCache.SET;

    private final String source;
    private final String secret;
    private final CellDiskCache disk;
    private final HttpClient client;
    private final Duration requestTimeout;
    private final AtomicBoolean firstFetchLogged = new AtomicBoolean();

    /** {@code disk} may be null: no disk copy. */
    public RemoteCellSource(String source, String secret, CellDiskCache disk, Duration connectTimeout,
                            Duration requestTimeout) {
        if (source == null || !(source.startsWith("https://") || source.startsWith("http://")))
            throw new IllegalArgumentException("personal_routing.cells_source must be an http(s) URL");
        if (secret == null || secret.isEmpty())
            throw new IllegalArgumentException("the cells secret is required with personal_routing.cells_source");
        this.source = source.endsWith("/") ? source.substring(0, source.length() - 1) : source;
        this.secret = secret;
        this.disk = disk;
        this.client = HttpClient.newBuilder().connectTimeout(connectTimeout).followRedirects(HttpClient.Redirect.NEVER).build();
        this.requestTimeout = requestTimeout;
    }

    @Override
    public Loaded load(String uid, String set) throws IOException {
        checkUid(uid);
        if (set == null || !SET.matcher(set).matches())
            throw new IllegalArgumentException("bad data set name");
        Copy copy = readDisk(uid, set);
        HttpResponse<byte[]> rsp;
        long t0 = System.currentTimeMillis();
        try {
            HttpRequest.Builder b = request(source + "/" + enc(uid) + "/" + enc(set));
            if (copy != null) b.header("If-None-Match", copy.etag);
            rsp = send(b.build());
        } catch (IOException e) {
            // classes only: the HTTP client's message is not ours and could name the request
            logFetch(set, "failed: " + e.getClass().getSimpleName()
                    + (e.getCause() == null ? "" : " (" + e.getCause().getClass().getSimpleName() + ")"), t0);
            return fallback(set, copy);
        }
        int status = rsp.statusCode();
        logFetch(set, "HTTP " + status + " " + rsp.body().length + " B", t0);
        switch (status) {
            case 304:
                if (copy == null) return null; // cannot happen without If-None-Match; route plain
                if (disk != null) disk.touch(uid, set, copy.etag);
                return new Loaded(copy.cells, copy.etag);
            case 200: {
                String etag = rsp.headers().firstValue("ETag").orElse("");
                PersonalCells cells;
                byte[] gz;
                try {
                    gz = isGzip(rsp.body()) ? rsp.body() : gzip(rsp.body());
                    cells = parse(gz); // a body that does not parse never reaches the disk
                } catch (IOException | RuntimeException e) {
                    // the class only: a parse message can quote a field of the user's cells
                    LOGGER.warn("personal: the cells of {} did not parse ({})", set, e.getClass().getSimpleName());
                    return fallback(set, copy);
                }
                // without an ETag a copy could never be revalidated
                if (disk != null && !etag.isEmpty()) disk.write(uid, set, gz, etag);
                return new Loaded(cells, etag);
            }
            case 204:
            case 404:
                // no cells / no such set: routes as /route, and an old copy must not keep routing personal
                if (disk != null) disk.delete(uid, set);
                return null;
            default:
                return fallback(set, copy);
        }
    }

    /** Memory entries stay until the store drops them; revalidation happens at the next load. */
    @Override
    public boolean isCurrent(String uid, String set, String version) {
        return true;
    }

    @Override
    public List<String> dataSets(String uid) throws IOException {
        checkUid(uid);
        HttpResponse<byte[]> rsp = send(request(source + "/" + enc(uid)).build());
        if (rsp.statusCode() == 204 || rsp.statusCode() == 404) return List.of();
        if (rsp.statusCode() != 200) throw new IOException("cells index: HTTP " + rsp.statusCode());
        // the activity service's index: {"sets": {"<group>_<season>": {...}, ...}, ...}
        TreeSet<String> names = new TreeSet<>();
        JSON.readTree(rsp.body()).path("sets").fieldNames().forEachRemaining(names::add);
        return List.copyOf(names);
    }

    /**
     * One call, bounded as a whole: the request timeout alone ends at the response headers, so a body that stalls
     * would hold the routing request; this caps headers and body together.
     */
    private HttpResponse<byte[]> send(HttpRequest req) throws IOException {
        CompletableFuture<HttpResponse<byte[]>> f = client.sendAsync(req, HttpResponse.BodyHandlers.ofByteArray());
        try {
            return f.get(requestTimeout.toMillis(), TimeUnit.MILLISECONDS);
        } catch (InterruptedException e) {
            f.cancel(true);
            Thread.currentThread().interrupt();
            throw new IOException("interrupted", e);
        } catch (TimeoutException e) {
            f.cancel(true);
            throw new IOException("no full answer in " + requestTimeout.toMillis() + " ms", e);
        } catch (ExecutionException e) {
            throw e.getCause() instanceof IOException ? (IOException) e.getCause() : new IOException(e.getCause());
        }
    }

    private HttpRequest.Builder request(String url) {
        return HttpRequest.newBuilder(URI.create(url)).timeout(requestTimeout).header("Authorization", "Bearer " + secret).GET();
    }

    /** The service gave no usable answer: the disk copy if one younger than the age is there (its age is not renewed). */
    private Loaded fallback(String set, Copy copy) {
        if (copy == null) {
            LOGGER.warn("personal: activity service unavailable and no disk copy of {}; routing without history", set);
            return null;
        }
        LOGGER.warn("personal: activity service unavailable; using the disk copy of {} ({})", set, copy.etag);
        return new Loaded(copy.cells, copy.etag);
    }

    private void logFetch(String set, String result, long t0) {
        long ms = System.currentTimeMillis() - t0;
        if (firstFetchLogged.compareAndSet(false, true))
            LOGGER.info("personal: FIRST cells fetch from {} since start: set {}, {}, {} ms", source, set, result, ms);
        else
            LOGGER.info("personal: cells fetch set {}: {}, {} ms", set, result, ms);
    }

    // --- disk copy ---

    private static final class Copy {
        final PersonalCells cells;
        final String etag;

        Copy(PersonalCells cells, String etag) {
            this.cells = cells;
            this.etag = etag;
        }
    }

    /** The disk copy if it is complete, unexpired and parses, else null. Parsed outside the cache's lock. */
    private Copy readDisk(String uid, String set) {
        if (disk == null) return null;
        CellDiskCache.Raw raw = disk.read(uid, set);
        if (raw == null) return null;
        try {
            return new Copy(parse(raw.gz), raw.etag);
        } catch (IOException | RuntimeException e) {
            LOGGER.warn("personal: ignoring a broken disk copy of {} ({})", set, e.getClass().getSimpleName());
            return null;
        }
    }

    // --- helpers ---

    private static void checkUid(String uid) {
        if (uid == null || !UID.matcher(uid).matches())
            throw new IllegalArgumentException("bad user id");
    }

    private static String enc(String s) {
        return URLEncoder.encode(s, StandardCharsets.UTF_8);
    }

    private static boolean isGzip(byte[] b) {
        return b.length >= 2 && (b[0] & 0xff) == 0x1f && (b[1] & 0xff) == 0x8b;
    }

    private static byte[] gzip(byte[] plain) throws IOException {
        ByteArrayOutputStream out = new ByteArrayOutputStream(plain.length / 4 + 64);
        try (GZIPOutputStream z = new GZIPOutputStream(out)) {
            z.write(plain);
        }
        return out.toByteArray();
    }

    static PersonalCells parse(byte[] gz) throws IOException {
        try (Reader r = new InputStreamReader(new GZIPInputStream(new ByteArrayInputStream(gz)), StandardCharsets.UTF_8)) {
            return PersonalCells.read(r);
        }
    }

    // for tests
    List<Path> diskFiles() throws IOException {
        return disk == null ? new ArrayList<>() : disk.files();
    }
}
