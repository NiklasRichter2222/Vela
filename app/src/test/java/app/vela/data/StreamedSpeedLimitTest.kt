package app.vela.data

import app.vela.core.model.LatLng
import app.vela.core.util.MvtLines
import app.vela.offline.PmtilesReader
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.ByteArrayOutputStream
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.file.Files
import java.time.LocalDateTime
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.ln
import kotlin.math.tan

class StreamedSpeedLimitTest {
    private val noon = LocalDateTime.of(2026, 10, 5, 12, 0)
    private val originLat = 38.55
    private val originLng = -121.74

    private fun pt(eastM: Double, northM: Double): LatLng {
        val k = 111_320.0 * cos(Math.toRadians(originLat))
        return LatLng(originLat + northM / 111_320.0, originLng + eastM / k)
    }

    private fun line(limit: String, vararg pts: LatLng): MvtLines.Line =
        MvtLines.Line(mapOf("maxspeed" to limit), pts.toList())

    @Test
    fun bridgeCrossingPrefersHeadingAlignedRoadOverCloserLowerRoad() {
        // Motorway underneath runs east-west at y = 0 (100 km/h).
        // Overpass road runs north-south at x = 0 (50 km/h).
        val motorwayBelow = line("100", pt(-100.0, 0.0), pt(100.0, 0.0))
        val bridgeAbove = line("50", pt(0.0, -100.0), pt(0.0, 100.0))
        // Fix sits 4 m north of the motorway centerline and 7 m east of the bridge centerline.
        val fix = pt(7.0, 4.0)
        val snap = StreamedSpeedLimit.snapLine(
            listOf(motorwayBelow, bridgeAbove),
            fix.lat, fix.lng,
            headingDeg = 0.0,
            prevPts = null,
            now = noon,
        )
        assertEquals(50.0, snap?.kmh ?: -1.0, 1e-6)
    }

    @Test
    fun shallowSkewedOverpassKeepsConnectedBridgeRoad() {
        // Skewed overpass crosses a 100 km/h highway at ~20 degrees.
        // Without continuity, at x=0,y=0 both ways are equidistant; slightly shifted, the wrong one is closer.
        val bridge = line("30", pt(-35.0, -100.0), pt(35.0, 100.0)) // ~19.3 deg
        val motorwayBelow = line("100", pt(0.0, -100.0), pt(0.0, 100.0)) // 0 deg
        // Fix is 1.5 m closer to the motorway below, but we were just on the bridge.
        val fix = pt(0.0, 0.0)
        val snap = StreamedSpeedLimit.snapLine(
            listOf(motorwayBelow, bridge),
            fix.lat, fix.lng,
            headingDeg = 15.0,
            prevPts = bridge.points,
            now = noon,
        )
        assertEquals(30.0, snap?.kmh ?: -1.0, 1e-6)
    }

    @Test
    fun freeDriveDoesNotPickUpParallelMotorway() {
        // Driving north on a 30 km/h service road at x = 0, parallel to a 100 km/h motorway 25 m east.
        val road30 = line("30", pt(0.0, -50.0), pt(0.0, 450.0))
        val motorway100 = line("100", pt(25.0, -50.0), pt(25.0, 450.0))
        val fix = pt(0.0, 0.0)
        // Slight 4 deg east drift in GPS heading would send a 300 m straight ray 21 m east, near the motorway.
        val upcoming = StreamedSpeedLimit.upcomingInLines(
            fix.lat, fix.lng,
            headingDeg = 4.0,
            lookAheadMeters = 300.0,
            currentLimitKmh = 30.0,
            prevPts = road30.points,
            now = noon,
        ) { _, _ -> listOf(road30, motorway100) }
        assertNull(upcoming)
    }

    @Test
    fun freeDriveStopsBeforeSidewaysSBendInsteadOfShootingAcrossIt() {
        // 30 km/h road heads north (0..60 m), then swings ~100 m west in a sideways S-bend,
        // before joining a 50 km/h road heading north again.
        // Another unrelated 50 km/h road sits straight north beyond the bend at x = 0.
        val approach = line(
            "30",
            pt(0.0, -40.0),
            pt(0.0, 60.0),
            pt(-100.0, 110.0), // sharp >60 deg turn west
            pt(-100.0, 170.0),
        )
        val afterBend = line("50", pt(-100.0, 170.0), pt(-100.0, 350.0))
        val unrelatedStraight = line("50", pt(0.0, 150.0), pt(0.0, 350.0))
        val lines = listOf(approach, afterBend, unrelatedStraight)

        val beforeBend = pt(0.0, 0.0)
        val beforeRes = StreamedSpeedLimit.upcomingInLines(
            beforeBend.lat, beforeBend.lng,
            headingDeg = 0.0,
            lookAheadMeters = 300.0,
            currentLimitKmh = 30.0,
            prevPts = approach.points,
            now = noon,
        ) { _, _ -> lines }
        assertNull(beforeRes)

        // Once on the straight section after the S-bend (at x = -100, y = 120), the 50 km/h change 50 m ahead is shown.
        val afterExit = pt(-100.0, 120.0)
        val afterRes = StreamedSpeedLimit.upcomingInLines(
            afterExit.lat, afterExit.lng,
            headingDeg = 0.0,
            lookAheadMeters = 300.0,
            currentLimitKmh = 30.0,
            prevPts = approach.points,
            now = noon,
        ) { _, _ -> lines }
        assertEquals(50.0, afterRes?.first ?: -1.0, 1e-6)
        assertTrue((afterRes?.second ?: 0.0) in 40.0..60.0)
    }

    @Test
    fun freeDriveFollowsConnectedRoadPastSideStreetToLimitChange() {
        val seg1 = line("30", pt(0.0, -40.0), pt(0.0, 120.0))
        val sideStreet = line("50", pt(0.0, 70.0), pt(80.0, 70.0))
        val seg2 = line("50", pt(0.0, 120.0), pt(0.0, 350.0))
        val fix = pt(0.0, 0.0)
        val res = StreamedSpeedLimit.upcomingInLines(
            fix.lat, fix.lng,
            headingDeg = 0.0,
            lookAheadMeters = 300.0,
            currentLimitKmh = 30.0,
            prevPts = seg1.points,
            now = noon,
        ) { _, _ -> listOf(seg1, sideStreet, seg2) }
        assertEquals(50.0, res?.first ?: -1.0, 1e-6)
        assertTrue((res?.second ?: 0.0) in 110.0..130.0)
    }

    @Test
    fun freeDriveCrossesTileBoundaryUsingAheadLookup() {
        // Tile A holds y <= 100 m; tile B holds y >= 100 m where the limit changes to 50 km/h.
        val borderLat = pt(0.0, 100.0).lat
        val tileA = listOf(line("30", pt(0.0, -40.0), pt(0.0, 100.0)))
        val tileB = listOf(line("50", pt(0.0, 100.0), pt(0.0, 300.0)))
        val fix = pt(0.0, 0.0)
        val res = StreamedSpeedLimit.upcomingInLines(
            fix.lat, fix.lng,
            headingDeg = 0.0,
            lookAheadMeters = 300.0,
            currentLimitKmh = 30.0,
            prevPts = tileA[0].points,
            now = noon,
        ) { qLat, _ -> if (qLat <= borderLat + 1e-6) tileA else tileB }
        assertEquals(50.0, res?.first ?: -1.0, 1e-6)
        assertTrue((res?.second ?: 0.0) in 95.0..105.0)
    }

    @Test
    fun freeDriveStopsAtInteriorShallowForkInsteadOfReportingChangePastIt() {
        val road30 = line("30", pt(0.0, -40.0), pt(0.0, 80.0), pt(0.0, 150.0))
        val after = line("50", pt(0.0, 150.0), pt(0.0, 300.0))
        val shallowFork = line("30", pt(0.0, 80.0), pt(30.0, 200.0)) // ~14 deg east fork at interior vertex y = 80
        val fix = pt(0.0, 0.0)

        val forked = StreamedSpeedLimit.upcomingInLines(
            fix.lat, fix.lng,
            headingDeg = 0.0,
            lookAheadMeters = 300.0,
            currentLimitKmh = 30.0,
            prevPts = road30.points,
            now = noon,
        ) { _, _ -> listOf(road30, after, shallowFork) }
        assertNull(forked)

        // Removing the shallow fork while keeping a 90-degree cross-street at y = 80 still reports the 50 km/h change.
        val crossStreet = line("30", pt(0.0, 80.0), pt(80.0, 80.0))
        val clear = StreamedSpeedLimit.upcomingInLines(
            fix.lat, fix.lng,
            headingDeg = 0.0,
            lookAheadMeters = 300.0,
            currentLimitKmh = 30.0,
            prevPts = road30.points,
            now = noon,
        ) { _, _ -> listOf(road30, after, crossStreet) }
        assertEquals(50.0, clear?.first ?: -1.0, 1e-6)
        assertTrue((clear?.second ?: 0.0) in 145.0..155.0)
    }

    @Test
    fun freeDriveJoinsBufferedTileFragmentsWithoutDoubleCountingOverlap() {
        // Tile A overlaps 10 m north of the y = 100 boundary; Tile B starts 10 m south of it.
        // Endpoints (y = 110 and y = 90) are 20 m apart (> 6 m), yet the segments overlap seamlessly.
        val borderLat = pt(0.0, 100.0).lat
        val tileA = listOf(line("30", pt(0.0, -40.0), pt(0.0, 110.0)))
        val tileB = listOf(
            line("30", pt(0.0, 90.0), pt(0.0, 160.0)),
            line("50", pt(0.0, 160.0), pt(0.0, 320.0)),
        )
        val fix = pt(0.0, 0.0)
        val res = StreamedSpeedLimit.upcomingInLines(
            fix.lat, fix.lng,
            headingDeg = 0.0,
            lookAheadMeters = 300.0,
            currentLimitKmh = 30.0,
            prevPts = tileA[0].points,
            now = noon,
        ) { qLat, _ -> if (qLat <= borderLat + 1e-6) tileA else tileB }
        assertEquals(50.0, res?.first ?: -1.0, 1e-6)
        // Must report ~160 m ahead (NOT 180 m from double-counting the 20 m tile buffer overlap).
        assertTrue("expected ~160 m, got ${res?.second}", (res?.second ?: 0.0) in 155.0..165.0)
    }

    @Test
    fun freeDriveStopsAtForkEvenWhenBothBranchesStartWithSameLimit() {
        val stem = line("30", pt(0.0, -40.0), pt(0.0, 60.0))
        val straightBranch = line("30", pt(0.0, 60.0), pt(3.0, 120.0))
        val straightLater50 = line("50", pt(3.0, 120.0), pt(6.0, 260.0))
        val rightBranch = line("30", pt(0.0, 60.0), pt(25.0, 180.0)) // ~12 deg fork, also starts at 30 km/h
        val fix = pt(0.0, 0.0)
        val res = StreamedSpeedLimit.upcomingInLines(
            fix.lat, fix.lng,
            headingDeg = 0.0,
            lookAheadMeters = 300.0,
            currentLimitKmh = 30.0,
            prevPts = stem.points,
            now = noon,
        ) { _, _ -> listOf(stem, straightBranch, straightLater50, rightBranch) }
        assertNull(res)
    }

    @Test
    fun concurrentArchiveReadsAndEvictionRemainConsistent() {
        val dir = Files.createTempDirectory("pmtiles-stress").toFile()
        try {
            val z = 14
            val n = 1 shl z
            val xExact = (originLng + 180.0) / 360.0 * n
            val x = floor(xExact).toInt().coerceIn(0, n - 1)
            val rad = Math.toRadians(originLat)
            val yExact = (1.0 - ln(tan(rad) + 1.0 / cos(rad)) / Math.PI) / 2.0 * n
            val y = floor(yExact).toInt().coerceIn(0, n - 1)
            val gy = ((yExact - y) * 4096.0).toInt().coerceIn(1, 4095)
            val tileBytes = buildMvtMaxspeedTile("50", gy)
            val uris = (0 until 8).map { idx ->
                val f = File(dir, "davis_$idx.pmtiles")
                f.writeBytes(buildSingleTilePmtiles(z, x, y, tileBytes))
                "pmtiles://file://${f.absolutePath}"
            }
            val pool = Executors.newFixedThreadPool(8)
            try {
                val tasks = (0 until 8).map { tid ->
                    Callable {
                        repeat(40) { step ->
                            // Mix shared archive contention on uris[0] with rotating across all 8 files (> 6 cache limit).
                            val uri = if (step % 2 == 0) uris[0] else uris[(tid + step) % uris.size]
                            val kmh = StreamedSpeedLimit.limitAt(
                                uris = listOf(uri),
                                lat = originLat,
                                lng = originLng,
                                recordContinuity = false,
                            )
                            assertEquals("tid=$tid step=$step", 50.0, kmh ?: -1.0, 1e-6)
                        }
                    }
                }
                pool.invokeAll(tasks).forEach { it.get() }
            } finally {
                pool.shutdownNow()
            }
        } finally {
            dir.deleteRecursively()
        }
    }

    private fun buildMvtMaxspeedTile(maxspeedValue: String, gy: Int): ByteArray {
        fun ByteArrayOutputStream.varint(v0: Long) {
            var v = v0
            while (true) {
                if ((v and 0x7FL.inv()) == 0L) { write(v.toInt()); return }
                write(((v and 0x7F) or 0x80).toInt())
                v = v ushr 7
            }
        }
        fun ByteArrayOutputStream.tag(field: Int, wire: Int) = varint(((field.toLong() shl 3) or wire.toLong()))
        fun ByteArrayOutputStream.bytesField(field: Int, data: ByteArray) { tag(field, 2); varint(data.size.toLong()); write(data) }
        fun ByteArrayOutputStream.strField(field: Int, s: String) = bytesField(field, s.toByteArray(Charsets.UTF_8))
        fun zz(n: Int): Long = ((n shl 1) xor (n shr 31)).toLong() and 0xFFFF_FFFFL

        // Line crossing the whole tile horizontally right through (originLat, originLng) at gy.
        val geom = ByteArrayOutputStream().apply {
            varint(((1 shl 3) or 1).toLong()); varint(zz(0)); varint(zz(gy))
            varint(((1 shl 3) or 2).toLong()); varint(zz(4096)); varint(zz(0))
        }.toByteArray()
        val tags = ByteArrayOutputStream().apply { varint(0); varint(0) }.toByteArray()
        val feature = ByteArrayOutputStream().apply {
            bytesField(2, tags)
            tag(3, 0); varint(2) // LINESTRING
            bytesField(4, geom)
        }.toByteArray()
        val value = ByteArrayOutputStream().apply { strField(1, maxspeedValue) }.toByteArray()
        val layer = ByteArrayOutputStream().apply {
            strField(1, "maxspeed")
            bytesField(2, feature)
            strField(3, "maxspeed")
            bytesField(4, value)
            tag(5, 0); varint(4096)
        }.toByteArray()
        return ByteArrayOutputStream().apply { bytesField(3, layer) }.toByteArray()
    }

    private fun buildSingleTilePmtiles(z: Int, x: Int, y: Int, tileBytes: ByteArray): ByteArray {
        fun ByteArrayOutputStream.varint(v0: Long) {
            var v = v0
            while (true) {
                if ((v and 0x7FL.inv()) == 0L) { write(v.toInt()); return }
                write(((v and 0x7F) or 0x80).toInt())
                v = v ushr 7
            }
        }
        val id = PmtilesReader.tileId(z, x, y)
        val rootDir = ByteArrayOutputStream().apply {
            varint(1) // 1 entry
            varint(id)
            varint(1) // runLength
            varint(tileBytes.size.toLong())
            varint(1) // offset = 0 (stored as v - 1)
        }.toByteArray()
        val rootOffset = 127L
        val tileDataOffset = rootOffset + rootDir.size
        val header = ByteBuffer.allocate(127).order(ByteOrder.LITTLE_ENDIAN).apply {
            put("PMTiles".toByteArray(Charsets.US_ASCII))
            put(3.toByte())
            putLong(8, rootOffset)
            putLong(16, rootDir.size.toLong())
            putLong(56, tileDataOffset)
            put(97, 1.toByte()) // internal compression = NONE
            put(98, 1.toByte()) // tile compression = NONE
            put(100, z.toByte()) // minZoom
            put(101, z.toByte()) // maxZoom
        }.array()
        return header + rootDir + tileBytes
    }
}
