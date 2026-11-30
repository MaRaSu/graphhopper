/*
 * Trailmap - Gravel Segment Analysis
 *
 * The owner's input rule for gravel (2026-11-26, algo/gravel_v2/LOG.md "Owner on the W66 causes"): "access=permit also
 * "no" for the purposes of gravel segments calculation". Gravel-only: registered by GravelImportRegistry and requested
 * only by the gravel analysis import, never by the routing graph (owner 2026-11-30: "Normal routing shall not have
 * changes to its graph that would grow the size of graph").
 */
package com.graphhopper.trailmap.analysis.gravel;

import com.graphhopper.reader.ReaderWay;
import com.graphhopper.routing.ev.BooleanEncodedValue;
import com.graphhopper.routing.ev.EdgeIntAccess;
import com.graphhopper.routing.ev.SimpleBooleanEncodedValue;
import com.graphhopper.routing.util.parsers.TagParser;
import com.graphhopper.storage.IntsRef;

import java.util.Collections;
import java.util.List;
import java.util.Map;

/**
 * Sets {@link #KEY} on an edge whose effective bicycle access is {@code permit}: the way's own tags, or, on the barrier
 * edge GraphHopper adds at a barrier node, the barrier node's tags. Effective access follows the OSM hierarchy as the
 * gravel_v2 rounds measured it (algo/gravel_v2/rounds/3/permit_input.py): {@code bicycle} decides if present, else
 * {@code vehicle}, else {@code access}; closed iff that value is exactly {@code permit}.
 */
public class GravelPermitParser implements TagParser {

    public static final String KEY = "gravel_permit";

    private final BooleanEncodedValue enc;

    public GravelPermitParser(BooleanEncodedValue enc) {
        this.enc = enc;
    }

    public static BooleanEncodedValue create() {
        return new SimpleBooleanEncodedValue(KEY);
    }

    @Override
    public void handleWayTags(int edgeId, EdgeIntAccess edgeIntAccess, ReaderWay way, IntsRef relationFlags) {
        boolean permit = "permit".equals(effective(way.getTag("bicycle"), way.getTag("vehicle"), way.getTag("access")));
        if (!permit && way.hasTag("gh:barrier_edge")) {
            List<Map<String, Object>> nodeTags = way.getTag("node_tags", Collections.emptyList());
            if (!nodeTags.isEmpty() && nodeTags.get(0).containsKey("barrier")) {
                Map<String, Object> t = nodeTags.get(0);
                permit = "permit".equals(effective(t.get("bicycle"), t.get("vehicle"), t.get("access")));
            }
        }
        if (permit) enc.setBool(false, edgeId, edgeIntAccess, true);
    }

    /** The first present value of bicycle, vehicle, access (as strings), or null. */
    static String effective(Object bicycle, Object vehicle, Object access) {
        Object v = bicycle != null ? bicycle : vehicle != null ? vehicle : access;
        return v == null ? null : v.toString();
    }
}
