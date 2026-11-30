package com.graphhopper.resources;

import com.graphhopper.GraphHopperConfig;
import com.graphhopper.trailmap.personal.CellDiskCache;
import com.graphhopper.trailmap.personal.PersonalStore;
import jakarta.ws.rs.ConstrainedTo;
import jakarta.ws.rs.RuntimeType;
import jakarta.ws.rs.core.FeatureContext;
import jakarta.inject.Inject;
import org.glassfish.jersey.internal.inject.InjectionManager;
import org.glassfish.jersey.internal.spi.ForcedAutoDiscoverable;
import org.glassfish.jersey.server.monitoring.ApplicationEvent;
import org.glassfish.jersey.server.monitoring.ApplicationEventListener;
import org.glassfish.jersey.server.monitoring.RequestEvent;
import org.glassfish.jersey.server.monitoring.RequestEventListener;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.HashMap;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;

/**
 * Trailmap: starts the personal-routing disk cache ({@link CellDiskCache}) when the server starts, so expired cells are
 * deleted from the first minute on, without any personal request, the cells secret or the activity service (W65,
 * algo/personal_routing/cells_retention_proposal.md P2). Found by Jersey through
 * {@code META-INF/services/org.glassfish.jersey.internal.spi.ForcedAutoDiscoverable}; no upstream file is changed.
 *
 * <p>It never stops the server: the constructor does nothing, and the configuration lookup, the listener registration
 * and the start are each inside a catch that logs the exception class only.
 *
 * <p>Also the one factory for the cache and the validated settings, used by {@link TrailmapPersonalRouteResource}:
 * <ul>
 * <li>{@code personal_routing.cells_disk_days}: 7, a whole number 1–7 (above 7 needs a code change, so a setting can't
 * break the retention promise);</li>
 * <li>{@code personal_routing.cells_disk_mb}: 512, a whole number 16–10240 (MiB, per process);</li>
 * <li>{@code personal_routing.cache_max_minutes}: 30, a whole number 1–60 (a RAM entry's maximum age).</li>
 * </ul>
 * Any other value (not a whole number, a quoted number, out of range) gives the default and one ERROR; never a stop.
 */
@ConstrainedTo(RuntimeType.SERVER)
public final class TrailmapPersonalCellsStart implements ForcedAutoDiscoverable {

    private static final Logger LOGGER = LoggerFactory.getLogger(TrailmapPersonalCellsStart.class);
    private static final long DAY_MS = 86_400_000L;
    private static final long MIB = 1024L * 1024L;

    /** One cache per directory; a new setting for the same directory closes the old one first. */
    private static final Map<Path, CellDiskCache> CACHES = new HashMap<>();
    /** Bad settings already reported (key=value), so a request path does not repeat the ERROR. */
    private static final Set<String> REPORTED = ConcurrentHashMap.newKeySet();

    public TrailmapPersonalCellsStart() {
        // nothing: discovery must not be able to fail
    }

    @Override
    public void configure(FeatureContext context) {
        try {
            if (context.getConfiguration().isRegistered(StartListener.class)) return;
            // by class: Jersey creates it with its own InjectionManager, which every Jersey server binds
            context.register(StartListener.class);
        } catch (Throwable t) {
            LOGGER.warn("personal: cells disk cache start hook not registered ({})", t.getClass().getSimpleName());
        }
    }

    /** At INITIALIZATION_FINISHED: the cache if {@code cells_disk_dir} is set; at DESTROY_FINISHED: closes it. */
    public static final class StartListener implements ApplicationEventListener {
        private final InjectionManager injectionManager;
        private volatile CellDiskCache started;

        @Inject
        public StartListener(InjectionManager injectionManager) {
            this.injectionManager = injectionManager;
        }

        @Override
        public void onEvent(ApplicationEvent event) {
            try {
                if (event.getType() == ApplicationEvent.Type.INITIALIZATION_FINISHED) {
                    GraphHopperConfig config = injectionManager.getInstance(GraphHopperConfig.class);
                    if (config != null) started = diskCache(config);
                } else if (event.getType() == ApplicationEvent.Type.DESTROY_FINISHED) {
                    CellDiskCache c = started;
                    started = null;
                    if (c != null) release(c);
                }
            } catch (Throwable t) {
                LOGGER.warn("personal: cells disk cache start failed ({})", t.getClass().getSimpleName());
            }
        }

        @Override
        public RequestEventListener onRequest(RequestEvent requestEvent) {
            return null;
        }
    }

    /**
     * The started cache for {@code personal_routing.cells_disk_dir}, or null when it is not set. The same instance for
     * the same directory and settings; with other settings the old one is closed (its operation in progress ends, later
     * ones are no-ops) before the new one starts.
     */
    static synchronized CellDiskCache diskCache(GraphHopperConfig config) {
        String d = config.getString("personal_routing.cells_disk_dir", "").trim();
        if (d.isEmpty()) return null;
        Path dir = Paths.get(d).toAbsolutePath().normalize();
        long ageMs = diskDays(config) * DAY_MS, capBytes = diskMb(config) * MIB;
        CellDiskCache c = CACHES.get(dir);
        if (c != null && !c.isClosed() && c.maxAgeMillis() == ageMs && c.capBytes() == capBytes) return c;
        if (c != null) c.close();
        c = new CellDiskCache(dir, ageMs, capBytes);
        CACHES.put(dir, c);
        c.start();
        LOGGER.info("personal: cells disk cache {}: age {} days, cap {} MiB, RAM age {} min", dir, diskDays(config),
                diskMb(config), cacheMaxMinutes(config));
        return c;
    }

    /** Closes a cache and forgets it, so the next {@link #diskCache} starts a fresh one. */
    static synchronized void release(CellDiskCache c) {
        if (CACHES.get(c.dir()) == c) CACHES.remove(c.dir());
        c.close();
    }

    static long diskDays(GraphHopperConfig config) {
        return wholeNumber(config, "personal_routing.cells_disk_days", 7, 1, 7);
    }

    static long diskMb(GraphHopperConfig config) {
        return wholeNumber(config, "personal_routing.cells_disk_mb", 512, 16, 10_240);
    }

    static long cacheMaxMinutes(GraphHopperConfig config) {
        return wholeNumber(config, "personal_routing.cache_max_minutes", PersonalStore.DEFAULT_MAX_AGE_MILLIS / 60_000, 1, 60);
    }

    /**
     * The setting if it is a whole number (an int or a long, as YAML gives it) in [min, max], else the default with one
     * ERROR. A quoted number counts as wrong: {@code PMap.getLong} would take it as unset without a word.
     */
    static long wholeNumber(GraphHopperConfig config, String key, long def, long min, long max) {
        Object v = config.asPMap().toMap().get(key);
        if (v == null) return def;
        if (v instanceof Integer || v instanceof Long || v instanceof Short || v instanceof Byte) {
            long n = ((Number) v).longValue();
            if (n >= min && n <= max) return n;
        }
        if (REPORTED.add(key + "=" + v))
            LOGGER.error("personal: {} must be a whole number {}-{}; got '{}', using {}", key, min, max, v, def);
        return def;
    }
}
