package com.graphhopper.trailmap.personal;

import com.graphhopper.storage.BaseGraph;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.*;

/**
 * The store drops a user's cells after the idle time even when no further request comes, and keeps
 * them while the user keeps routing.
 */
public class PersonalStoreTest {

    @TempDir
    Path cellsDir;

    private PersonalStore store(long ttlMillis) throws IOException {
        Files.createDirectories(cellsDir.resolve("u"));
        Files.writeString(cellsDir.resolve("u").resolve("set.csv"), "x,y,rides\n1,2,3\n");
        BaseGraph graph = new BaseGraph.Builder(4).create();
        graph.edge(0, 1).setDistance(10);
        return new PersonalStore(cellsDir, graph, ttlMillis, 8);
    }

    @Test
    void sweepIntervalIsAFifthOfTheTtlBetweenOneSecondAndOneMinute() {
        assertEquals(60_000, PersonalStore.sweepIntervalMillis(5 * 60_000));
        assertEquals(1_000, PersonalStore.sweepIntervalMillis(200));
        assertEquals(12_000, PersonalStore.sweepIntervalMillis(60_000));
    }

    @Test
    void idleEntryIsDroppedWithoutAnotherRequest() throws Exception {
        try (PersonalStore s = store(200)) {
            assertNotNull(s.get("u", "set"));
            assertEquals(1, s.size());
            long deadline = System.currentTimeMillis() + 5_000;
            while (s.size() > 0 && System.currentTimeMillis() < deadline)
                Thread.onSpinWait();
            assertEquals(0, s.size(), "the background sweep should have dropped the idle entry");
        }
    }

    @Test
    void usedEntryStaysAndIsReused() throws Exception {
        try (PersonalStore s = store(60_000)) {
            assertFalse(s.get("u", "set").cached);
            s.sweep();
            assertEquals(1, s.size());
            assertTrue(s.get("u", "set").cached);
        }
    }

    /** P1: an entry in constant use is dropped once its load started longer ago than the maximum age, then reloaded. */
    @Test
    void anEntryInUseIsReloadedAfterTheMaximumAge() throws Exception {
        Files.createDirectories(cellsDir.resolve("u"));
        Files.writeString(cellsDir.resolve("u").resolve("set.csv"), "x,y,rides\n1,2,3\n");
        BaseGraph graph = new BaseGraph.Builder(4).create();
        graph.edge(0, 1).setDistance(10);
        try (PersonalStore s = new PersonalStore(new DirCellSource(cellsDir), graph, 60_000, 300, 8)) {
            assertFalse(s.get("u", "set").cached);
            assertTrue(s.get("u", "set").cached, "inside the age: from RAM, no load");
            long t0 = System.currentTimeMillis();
            boolean reloaded = false;
            while (!reloaded && System.currentTimeMillis() - t0 < 3_000) {
                reloaded = !s.get("u", "set").cached;
                Thread.sleep(10);
            }
            assertTrue(reloaded, "used every 10 ms, still reloaded after the 300 ms age");
        }
    }

    /** P3e: the full-store drop (with its it.next() inside the log call), the idle and age drops, and the missing-set error name no user. */
    @Test
    void dropsAndErrorsNameNoUser() throws Exception {
        String user = "dummyUserZ9";
        ch.qos.logback.classic.Logger root = (ch.qos.logback.classic.Logger) org.slf4j.LoggerFactory.getLogger(org.slf4j.Logger.ROOT_LOGGER_NAME);
        ch.qos.logback.core.read.ListAppender<ch.qos.logback.classic.spi.ILoggingEvent> logs = new ch.qos.logback.core.read.ListAppender<>();
        logs.start();
        root.addAppender(logs);
        ch.qos.logback.classic.Logger pkg = (ch.qos.logback.classic.Logger) org.slf4j.LoggerFactory.getLogger("com.graphhopper.trailmap.personal");
        ch.qos.logback.classic.Level level = pkg.getLevel();
        pkg.setLevel(ch.qos.logback.classic.Level.INFO);
        BaseGraph graph = new BaseGraph.Builder(4).create();
        graph.edge(0, 1).setDistance(10);
        try {
            for (String u : new String[]{user + "a", user + "b", user + "c"}) {
                Files.createDirectories(cellsDir.resolve(u));
                Files.writeString(cellsDir.resolve(u).resolve("set.csv"), "x,y,rides\n1,2,3\n");
            }
            try (PersonalStore s = new PersonalStore(new DirCellSource(cellsDir), graph, 60_000, 60_000, 2)) {
                s.get(user + "a", "set");
                s.get(user + "b", "set");
                s.get(user + "c", "set");
                assertEquals(2, s.size(), "the full store still evicts");
                IllegalArgumentException e = assertThrows(IllegalArgumentException.class, () -> s.cells(user + "a", "nope"));
                assertFalse(e.getMessage().contains(user), e.getMessage());
            }
            try (PersonalStore s = new PersonalStore(new DirCellSource(cellsDir), graph, 50, 60_000, 8)) {
                s.get(user + "a", "set");
                Thread.sleep(80);
                s.sweep();
                assertEquals(0, s.size());
            }
            try (PersonalStore s = new PersonalStore(new DirCellSource(cellsDir), graph, 60_000, 50, 8)) {
                s.get(user + "a", "set");
                Thread.sleep(80);
                s.sweep();
                assertEquals(0, s.size());
            }
            assertTrue(logs.list.stream().anyMatch(e -> e.getFormattedMessage().contains("store full")));
            assertTrue(logs.list.stream().anyMatch(e -> e.getFormattedMessage().contains("unused for")));
            assertTrue(logs.list.stream().anyMatch(e -> e.getFormattedMessage().contains("loaded 0 min ago")));
            for (ch.qos.logback.classic.spi.ILoggingEvent e : logs.list)
                assertFalse(e.getFormattedMessage().contains(user), "user in log: " + e.getFormattedMessage());
        } finally {
            pkg.setLevel(level);
            root.detachAppender(logs);
        }
    }

    @Test
    void closeDropsEverything() throws Exception {
        PersonalStore s = store(60_000);
        s.get("u", "set");
        s.close();
        assertEquals(0, s.size());
    }
}
