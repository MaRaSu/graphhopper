package com.graphhopper.trailmap.analysis.gravel.role;

import com.graphhopper.routing.ev.BooleanEncodedValue;
import com.graphhopper.routing.ev.EnumEncodedValue;
import com.graphhopper.routing.ev.RoadClass;
import com.graphhopper.routing.ev.UrbanDensity;
import com.graphhopper.routing.ev.VehicleAccess;
import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.trailmap.analysis.gravel.GravelAnalysisConfig;
import com.graphhopper.trailmap.shared.GravelScale;
import com.graphhopper.trailmap.shared.MtbScale;
import com.graphhopper.trailmap.shared.PredictedSurface;
import com.graphhopper.util.EdgeIteratorState;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.util.EnumSet;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Unit tests for the two <b>near-miss candidate</b> predicates on {@link EdgeRoleClassifier}:
 * {@link EdgeRoleClassifier#isNearMissCandidate} (the {@code road_surface} kind — a road that would
 * be TARGET but for a missing surface tag) and {@link EdgeRoleClassifier#isTrackCandidate} (the
 * {@code track} kind — an untagged/rough {@code highway=track}).
 *
 * <p>Unlike {@link EdgeRoleClassifierTest}, which drives the decoded-values {@code classify}
 * overload and can pass null encoded values, these predicates read an {@link EdgeIteratorState}, so
 * the fixture builds a real {@link EncodingManager} + {@link BaseGraph} and sets the encoded values
 * per edge.</p>
 *
 * <p>Each test also asserts the <b>baseline role</b> where it matters: the near-miss pass promotes
 * only edges the baseline cascade puts in {@code ANCHOR}, so a predicate returning true on an edge
 * that is already TARGET (or is IGNORED) would never actually fire. The two facts belong together.</p>
 *
 * <p>These tests exercise the classification predicates only — never the network filter — so they
 * are unaffected by changes to grid/anchoring logic.</p>
 */
class NearMissCandidateTest {

    private GravelAnalysisConfig cfg;
    private EnumEncodedValue<RoadClass> rcEnc;
    private EnumEncodedValue<GravelScale> gsEnc;
    private EnumEncodedValue<MtbScale> mtbEnc;
    private EnumEncodedValue<PredictedSurface> psEnc;
    private EnumEncodedValue<UrbanDensity> udEnc;
    private BooleanEncodedValue bikeEnc;
    private BaseGraph graph;
    private EdgeRoleClassifier classifier;
    private int nextNode;

    @BeforeEach
    void setUp() {
        buildFixture(true);
    }

    /**
     * (Re)build the fixture graph and classifier. With {@code withUrbanDensity=false} the
     * {@code urban_density} encoded value is absent, which is the case the near-miss pass guards
     * against (a graph imported without the near-miss flag).
     */
    private void buildFixture(boolean withUrbanDensity) {
        cfg = new GravelAnalysisConfig();
        // Required by validate(); irrelevant to the predicates, which never consult a length.
        cfg.gravelSizeThresholdM = 2000;

        rcEnc = RoadClass.create();
        gsEnc = GravelScale.create();
        mtbEnc = MtbScale.create();
        psEnc = PredictedSurface.create();
        udEnc = withUrbanDensity ? UrbanDensity.create() : null;
        bikeEnc = VehicleAccess.create("bike");

        EncodingManager.Builder b = EncodingManager.start()
                .add(rcEnc).add(gsEnc).add(mtbEnc).add(psEnc).add(bikeEnc);
        if (udEnc != null)
            b.add(udEnc);
        EncodingManager em = b.build();

        graph = new BaseGraph.Builder(em).create();
        classifier = EdgeRoleClassifier.create(cfg, em);
        nextNode = 0;
    }

    /** One fresh two-node edge carrying the given encoded values. */
    private EdgeIteratorState edge(RoadClass rc, GravelScale gs, PredictedSurface ps, MtbScale mtb,
                                   UrbanDensity ud, boolean bikeAccess) {
        int a = nextNode++;
        int b = nextNode++;
        graph.getNodeAccess().setNode(a, 0.0, 0.0001 * a);
        graph.getNodeAccess().setNode(b, 0.0, 0.0001 * b);
        EdgeIteratorState e = graph.edge(a, b).setDistance(100);
        e.set(rcEnc, rc);
        e.set(gsEnc, gs);
        e.set(psEnc, ps);
        e.set(mtbEnc, mtb);
        if (udEnc != null)
            e.set(udEnc, ud);
        e.set(bikeEnc, bikeAccess, bikeAccess);
        return e;
    }

    /**
     * The {@code road_surface} shape: a minor road with no surface/tracktype/smoothness/mtb tags, so
     * {@code PredictedSurfaceParser} rule 2b gives it the ambiguous {@code ASPHALT_OR_UNPAVED}.
     */
    private EdgeIteratorState untaggedRoad(UrbanDensity ud) {
        return edge(RoadClass.UNCLASSIFIED, GravelScale.ZERO_PLUS, PredictedSurface.ASPHALT_OR_UNPAVED,
                MtbScale.UNKNOWN, ud, true);
    }

    /**
     * The {@code track} shape: {@code highway=track} with no surface tag, which
     * {@code GravelScaleParser} rule 10 puts in band THREE.
     */
    private EdgeIteratorState untaggedTrack(UrbanDensity ud) {
        return edge(RoadClass.TRACK, GravelScale.THREE, PredictedSurface.ROUGH_GRAVEL,
                MtbScale.UNKNOWN, ud, true);
    }

    // ---------------------------------------------------------------- road_surface candidates

    @Test
    void untaggedRuralRoadIsARoadSurfaceCandidate() {
        EdgeIteratorState e = untaggedRoad(UrbanDensity.RURAL);
        // The baseline cascade must leave it in ANCHOR — that is what makes it promotable at all.
        assertEquals(EdgeRole.ANCHOR, classifier.classify(e),
                "an ambiguous-surface road is ANCHOR in the baseline (the surface gate rejects it)");
        assertTrue(classifier.isNearMissCandidate(e));
    }

    @Test
    void onlyTheConfiguredUrbanDensitiesQualify() {
        // Default candidateUrbanDensities = {RURAL}: an untagged street in a built-up area is far
        // more likely to be plain asphalt, so it is not a survey target.
        assertTrue(classifier.isNearMissCandidate(untaggedRoad(UrbanDensity.RURAL)));
        assertFalse(classifier.isNearMissCandidate(untaggedRoad(UrbanDensity.RESIDENTIAL)));
        assertFalse(classifier.isNearMissCandidate(untaggedRoad(UrbanDensity.CITY)));

        // The set is a lever, not a constant: admitting RESIDENTIAL admits those edges.
        cfg.candidateUrbanDensities = EnumSet.of(UrbanDensity.RURAL, UrbanDensity.RESIDENTIAL);
        assertTrue(classifier.isNearMissCandidate(untaggedRoad(UrbanDensity.RESIDENTIAL)));
        assertFalse(classifier.isNearMissCandidate(untaggedRoad(UrbanDensity.CITY)));
    }

    @Test
    void aCommittedSurfaceIsNotACandidate() {
        // There is no missing tag to fix: a compacted rural road is already qualifying gravel.
        EdgeIteratorState e = edge(RoadClass.UNCLASSIFIED, GravelScale.ZERO_PLUS,
                PredictedSurface.COMPACTED, MtbScale.UNKNOWN, UrbanDensity.RURAL, true);
        assertEquals(EdgeRole.TARGET, classifier.classify(e), "already real gravel, not a near miss");
        assertFalse(classifier.isNearMissCandidate(e));

        // ASPHALT is a committed paved prediction — likewise nothing for a mapper to fix.
        EdgeIteratorState paved = edge(RoadClass.UNCLASSIFIED, GravelScale.ZERO_PLUS,
                PredictedSurface.ASPHALT, MtbScale.UNKNOWN, UrbanDensity.RURAL, true);
        assertFalse(classifier.isNearMissCandidate(paved));
    }

    @Test
    void aNonTargetGravelBandIsNotACandidate() {
        // The candidate must pass the same quality clause as TARGET; only the surface is missing.
        EdgeIteratorState e = edge(RoadClass.UNCLASSIFIED, GravelScale.TWO,
                PredictedSurface.ASPHALT_OR_UNPAVED, MtbScale.UNKNOWN, UrbanDensity.RURAL, true);
        assertFalse(classifier.isNearMissCandidate(e));
    }

    @Test
    void anMtbTrailScaleRejectsACandidate() {
        // mtbTrailScales is empty by default; when set it must gate candidates as it gates TARGET.
        cfg.mtbTrailScales = EnumSet.of(MtbScale.TWO);
        EdgeIteratorState technical = edge(RoadClass.UNCLASSIFIED, GravelScale.ZERO_PLUS,
                PredictedSurface.ASPHALT_OR_UNPAVED, MtbScale.TWO, UrbanDensity.RURAL, true);
        assertFalse(classifier.isNearMissCandidate(technical));
        // ...and an un-gated mtb_scale on the same shape still qualifies.
        assertTrue(classifier.isNearMissCandidate(untaggedRoad(UrbanDensity.RURAL)));
    }

    @Test
    void aBikeInaccessibleWayIsNotACandidate() {
        EdgeIteratorState blocked = edge(RoadClass.UNCLASSIFIED, GravelScale.ZERO_PLUS,
                PredictedSurface.ASPHALT_OR_UNPAVED, MtbScale.UNKNOWN, UrbanDensity.RURAL, false);
        assertFalse(classifier.isNearMissCandidate(blocked));
    }

    @Test
    void withoutUrbanDensityNothingIsARoadSurfaceCandidate() {
        // Documented guard: with no urban_density the urban filter cannot be applied, so rather than
        // flagging every untagged street the predicate flags nothing.
        buildFixture(false);
        assertFalse(classifier.isNearMissCandidate(untaggedRoad(UrbanDensity.RURAL)));
    }

    // ---------------------------------------------------------------------- track candidates

    @Test
    void untaggedTrackIsATrackCandidate() {
        EdgeIteratorState e = untaggedTrack(UrbanDensity.RURAL);
        assertEquals(EdgeRole.ANCHOR, classifier.classify(e),
                "a band-THREE track is ANCHOR in the baseline, so it is promotable");
        assertTrue(classifier.isTrackCandidate(e));
    }

    @Test
    void trackCandidatesAreNotUrbanGated() {
        // Deliberate asymmetry with isNearMissCandidate: a track is rarely urban asphalt, so the
        // urban_density filter does not apply to this kind.
        assertTrue(classifier.isTrackCandidate(untaggedTrack(UrbanDensity.RESIDENTIAL)));
        assertTrue(classifier.isTrackCandidate(untaggedTrack(UrbanDensity.CITY)));
    }

    @Test
    void withoutUrbanDensityTrackCandidatesStillWork() {
        // The contrast with withoutUrbanDensityNothingIsARoadSurfaceCandidate: this predicate never
        // reads urban_density, so its answer does not depend on the EV being present.
        buildFixture(false);
        assertTrue(classifier.isTrackCandidate(untaggedTrack(UrbanDensity.RURAL)));
    }

    @Test
    void aHikeABikeTrackIsNotATrackCandidate() {
        // Band FOUR tracks are IGNORED by the baseline cascade, so they never reach promotion; the
        // predicate agrees independently.
        EdgeIteratorState e = edge(RoadClass.TRACK, GravelScale.FOUR, PredictedSurface.GROUND,
                MtbScale.UNKNOWN, UrbanDensity.RURAL, true);
        assertEquals(EdgeRole.IGNORED, classifier.classify(e));
        assertFalse(classifier.isTrackCandidate(e));
    }

    @Test
    void onlyTracksAreTrackCandidates() {
        // Same band, other road classes: not this kind.
        assertFalse(classifier.isTrackCandidate(edge(RoadClass.SERVICE, GravelScale.THREE,
                PredictedSurface.ROUGH_GRAVEL, MtbScale.UNKNOWN, UrbanDensity.RURAL, true)));
        assertFalse(classifier.isTrackCandidate(edge(RoadClass.UNCLASSIFIED, GravelScale.THREE,
                PredictedSurface.ROUGH_GRAVEL, MtbScale.UNKNOWN, UrbanDensity.RURAL, true)));
    }

    @Test
    void aBikeInaccessibleTrackIsNotACandidate() {
        assertFalse(classifier.isTrackCandidate(edge(RoadClass.TRACK, GravelScale.THREE,
                PredictedSurface.ROUGH_GRAVEL, MtbScale.UNKNOWN, UrbanDensity.RURAL, false)));
    }

    @Test
    void theTrackBandIsALever() {
        // Empty disables the kind entirely; widening it admits another band.
        cfg.candidateTrackGravelScales = EnumSet.noneOf(GravelScale.class);
        assertFalse(classifier.isTrackCandidate(untaggedTrack(UrbanDensity.RURAL)));

        cfg.candidateTrackGravelScales = EnumSet.of(GravelScale.TWO, GravelScale.THREE);
        assertTrue(classifier.isTrackCandidate(untaggedTrack(UrbanDensity.RURAL)));
        assertTrue(classifier.isTrackCandidate(edge(RoadClass.TRACK, GravelScale.TWO,
                PredictedSurface.ROUGH_GRAVEL, MtbScale.UNKNOWN, UrbanDensity.RURAL, true)));
    }

    // ------------------------------------------------------------------------ the two kinds

    @Test
    void theTwoCandidateKindsDoNotOverlap() {
        // The promoting caller tests isNearMissCandidate first and falls back to isTrackCandidate;
        // with the default bands the two are disjoint, so the order cannot silently mislabel.
        EdgeIteratorState road = untaggedRoad(UrbanDensity.RURAL);
        assertTrue(classifier.isNearMissCandidate(road));
        assertFalse(classifier.isTrackCandidate(road));

        EdgeIteratorState track = untaggedTrack(UrbanDensity.RURAL);
        assertTrue(classifier.isTrackCandidate(track));
        assertFalse(classifier.isNearMissCandidate(track),
                "band THREE is not a target band, so a track is never the road_surface kind");
    }
}
