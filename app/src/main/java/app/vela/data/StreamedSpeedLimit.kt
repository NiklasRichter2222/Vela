package app.vela.data

import app.vela.core.data.OsmMaxspeed
import app.vela.core.model.LatLng
import app.vela.core.model.bearingTo
import app.vela.core.model.destinationPoint
import app.vela.core.model.distanceTo
import app.vela.core.util.MvtLines
import app.vela.offline.PmtilesReader
import okhttp3.OkHttpClient
import java.io.File
import java.time.LocalDateTime
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.ln
import kotlin.math.tan

/**
 * The posted limit under the car, read from the speed-limit archive itself: the one tile the car
 * is in, kept until it leaves it. The limits used to be mounted on the map as an invisible layer
 * and read back with a rendered-features query, which made the map load every tile of the archive
 * the tilted view covered, hundreds of range requests every ten seconds of a drive, for one number.
 */
object StreamedSpeedLimit {
    /** Set once at start (the shared client); null = no lookups. */
    @Volatile var http: OkHttpClient? = null

    private const val SNAP_M = 20.0
    private const val CONTINUITY_SNAP_M = 12.0
    private const val SNAP_BEARING_TOL_DEG = 35.0
    private const val FREE_DRIVE_MAX_DRIFT_DEG = 45.0
    private const val FREE_DRIVE_MAX_TURN_DEG = 35.0
    private const val FREE_DRIVE_NODE_TURN_DEG = 30.0
    private const val MISS_RETRY_MS = 60_000L
    private const val TILE_OVERLAP_JOIN_M = 3.0
    private val cacheLock = Any()

    private class CachedArchive(val archive: PmtilesReader.Archive) {
        val ioLock = Any()
        var refs = 0
        var evicted = false
    }

    private val archives = HashMap<String, CachedArchive>()
    private class Held(val lines: List<MvtLines.Line>, val at: Long)
    private val tiles = object : LinkedHashMap<String, Held>(16, 0.75f, true) {
        override fun removeEldestEntry(e: MutableMap.MutableEntry<String, Held>?) = size > 12
    }
    @Volatile private var lastMatchedPts: List<LatLng>? = null

    internal data class LineSnap(
        val line: MvtLines.Line,
        val segIdx: Int,
        val forward: Boolean?,
        val proj: LatLng,
        val distM: Double,
        val kmh: Double,
    )

    internal fun clearContinuity() {
        synchronized(cacheLock) { lastMatchedPts = null }
    }

    internal fun directedAngleDiff(aDeg: Double, bDeg: Double): Double {
        return abs(((aDeg - bDeg) % 360.0 + 540.0) % 360.0 - 180.0)
    }

    internal fun linesConnected(a: List<LatLng>, b: List<LatLng>, maxGapM: Double = 6.0): Boolean {
        if (a === b) return true
        if (a.isEmpty() || b.isEmpty()) return false
        val refLat = a[0].lat
        val k = 111_320.0 * cos(Math.toRadians(refLat))
        val max2 = maxGapM * maxGapM
        for (pa in a) {
            for (pb in b) {
                val dx = (pa.lng - pb.lng) * k
                val dy = (pa.lat - pb.lat) * 111_320.0
                if (dx * dx + dy * dy <= max2) return true
            }
        }
        return false
    }

    internal fun snapLine(
        lines: List<MvtLines.Line>,
        lat: Double,
        lng: Double,
        headingDeg: Double?,
        prevPts: List<LatLng>?,
        now: LocalDateTime,
    ): LineSnap? {
        val k = 111_320.0 * cos(Math.toRadians(lat))
        var bestAny: LineSnap? = null
        var bestConnected: LineSnap? = null
        for (l in lines) {
            val pts = l.points
            if (pts.size < 2) continue
            val connected = prevPts != null && linesConnected(prevPts, pts)
            for (i in 0 until pts.size - 1) {
                val ax = (pts[i].lng - lng) * k
                val ay = (pts[i].lat - lat) * 111_320.0
                val bx = (pts[i + 1].lng - lng) * k
                val by = (pts[i + 1].lat - lat) * 111_320.0
                val dx = bx - ax
                val dy = by - ay
                val isForward: Boolean? = if (headingDeg != null && (dx != 0.0 || dy != 0.0)) {
                    val segFwdDeg = (Math.toDegrees(kotlin.math.atan2(dx, dy)) + 360.0) % 360.0
                    val fwdDiff = directedAngleDiff(headingDeg, segFwdDeg)
                    val bwdDiff = directedAngleDiff(headingDeg, (segFwdDeg + 180.0) % 360.0)
                    if (minOf(fwdDiff, bwdDiff) > SNAP_BEARING_TOL_DEG) continue
                    fwdDiff <= bwdDiff
                } else {
                    null
                }
                val kmh = OsmMaxspeed.fromTags(
                    l.props["maxspeed"], l.props["maxspeed:forward"], l.props["maxspeed:backward"],
                    l.props["maxspeed:conditional"], now, isForward,
                ) ?: continue
                val len = dx * dx + dy * dy
                val t = if (len == 0.0) 0.0 else (-(ax * dx + ay * dy) / len).coerceIn(0.0, 1.0)
                val d = hypot(ax + t * dx, ay + t * dy)
                if (d >= SNAP_M) continue
                val proj = LatLng(
                    pts[i].lat + (pts[i + 1].lat - pts[i].lat) * t,
                    pts[i].lng + (pts[i + 1].lng - pts[i].lng) * t,
                )
                val cand = LineSnap(l, i, isForward, proj, d, kmh)
                if (bestAny == null || d < bestAny.distM) bestAny = cand
                if (connected && d <= CONTINUITY_SNAP_M && (bestConnected == null || d < bestConnected.distM)) {
                    bestConnected = cand
                }
            }
        }
        return bestConnected ?: bestAny
    }

    private fun tileLines(uri: String, lat: Double, lng: Double): List<MvtLines.Line> {
        val entry = acquireArchive(uri) ?: return emptyList()
        try {
            // Serialize I/O per archive so concurrent callers never interleave file seeks, while
            // keeping cacheLock free for map/refcount state only.
            val h = synchronized(entry.ioLock) { entry.archive.header } ?: run {
                evictArchive(uri, entry)
                return emptyList()
            }
            val z = h.maxZoom
            val n = 1 shl z
            val x = floor((lng + 180.0) / 360.0 * n).toInt().coerceIn(0, n - 1)
            val r = Math.toRadians(lat)
            val y = floor((1.0 - ln(tan(r) + 1.0 / cos(r)) / Math.PI) / 2.0 * n).toInt().coerceIn(0, n - 1)
            val key = "$uri|$z|$x|$y"
            val now = android.os.SystemClock.elapsedRealtime()
            val existing = synchronized(cacheLock) { tiles[key] }
            if (existing != null && !(existing.lines.isEmpty() && now - existing.at > MISS_RETRY_MS)) {
                return existing.lines
            }
            val raw = synchronized(entry.ioLock) { entry.archive.tile(z, x, y) }
            if (entry.archive.replaced) {
                evictArchive(uri, entry)
                return emptyList()
            }
            val decoded = if (raw == null) emptyList()
            else runCatching { MvtLines.decode(raw, z, x, y, "maxspeed") }.getOrDefault(emptyList())
            val held = Held(decoded, now)
            synchronized(cacheLock) { tiles[key] = held }
            return held.lines
        } finally {
            releaseArchive(entry)
        }
    }

    private fun linesForPoint(uris: List<String>, lat: Double, lng: Double): List<MvtLines.Line> =
        if (uris.size == 1) tileLines(uris[0], lat, lng)
        else uris.flatMap { tileLines(it, lat, lng) }

    /** km/h at the point from the first of [uris] (`pmtiles://https://..` or `pmtiles://file://..`)
     *  that has a limit there, or null. Blocking: call off the main thread. */
    fun limitAt(
        uris: List<String>,
        lat: Double,
        lng: Double,
        headingDeg: Double? = null,
        recordContinuity: Boolean = true,
    ): Double? {
        val now = app.vela.ui.DemoClock.now() ?: LocalDateTime.now()
        val prevPts = if (recordContinuity) lastMatchedPts else null
        for (uri in uris) {
            val snap = snapLine(tileLines(uri, lat, lng), lat, lng, headingDeg, prevPts, now)
            if (snap != null) {
                if (recordContinuity) lastMatchedPts = snap.line.points
                return snap.kmh
            }
        }
        return null
    }

    /** First speed limit change `(limitKmh, distanceAheadMeters)` walking along the connected road
     *  ahead from ([lat],[lng]) moving [headingDeg] within [lookAheadMeters], or null. */
    fun upcomingLimitAhead(
        uris: List<String>,
        lat: Double,
        lng: Double,
        headingDeg: Double,
        lookAheadMeters: Double,
        currentLimitKmh: Double?,
    ): Pair<Double, Double>? {
        if (uris.isEmpty()) return null
        return upcomingInLines(
            lat, lng, headingDeg, lookAheadMeters, currentLimitKmh,
            lastMatchedPts, app.vela.ui.DemoClock.now() ?: LocalDateTime.now(),
        ) { pLat, pLng -> linesForPoint(uris, pLat, pLng) }
    }

    private data class LineBranch(
        val line: MvtLines.Line,
        val entryPt: LatLng,
        val nextIdx: Int,
        val forward: Boolean,
        val stepToEntryM: Double,
        val remainingM: Double,
        val outBrg: Double,
        val kmh: Double,
    )

    private fun lineVisitKey(pts: List<LatLng>, forward: Boolean): String {
        val a = pts.first()
        val b = pts.last()
        return "${(a.lat * 1e6).toLong()},${(a.lng * 1e6).toLong()}|${(b.lat * 1e6).toLong()},${(b.lng * 1e6).toLong()}|$forward"
    }

    private fun remainingPolyMeters(pts: List<LatLng>, entryPt: LatLng, nextIdx: Int, forward: Boolean): Double {
        if (nextIdx !in pts.indices) return 0.0
        val step = if (forward) 1 else -1
        var sum = 0.0
        var prev = entryPt
        var i = nextIdx
        while (i in pts.indices) {
            val v = pts[i]
            sum += prev.distanceTo(v)
            prev = v
            i += step
        }
        return sum
    }

    private fun pointAheadAlongBranch(branch: LineBranch, distAheadM: Double): LatLng {
        val pts = branch.line.points
        val step = if (branch.forward) 1 else -1
        var rem = distAheadM
        var prev = branch.entryPt
        var i = branch.nextIdx
        while (i in pts.indices) {
            val v = pts[i]
            val seg = prev.distanceTo(v)
            if (rem <= seg && seg > 1e-6) {
                val frac = rem / seg
                return LatLng(prev.lat + (v.lat - prev.lat) * frac, prev.lng + (v.lng - prev.lng) * frac)
            }
            rem -= seg
            prev = v
            i += step
        }
        return prev
    }

    private fun pointNearAheadPolyline(p: LatLng, branch: LineBranch, maxDistM: Double): Boolean {
        val pts = branch.line.points
        val step = if (branch.forward) 1 else -1
        val k = 111_320.0 * cos(Math.toRadians(p.lat))
        var prev = branch.entryPt
        var i = branch.nextIdx
        while (i in pts.indices) {
            val v = pts[i]
            val ax = (prev.lng - p.lng) * k
            val ay = (prev.lat - p.lat) * 111_320.0
            val bx = (v.lng - p.lng) * k
            val by = (v.lat - p.lat) * 111_320.0
            val dx = bx - ax
            val dy = by - ay
            val len = dx * dx + dy * dy
            val t = if (len == 0.0) 0.0 else (-(ax * dx + ay * dy) / len).coerceIn(0.0, 1.0)
            if (hypot(ax + t * dx, ay + t * dy) <= maxDistM) return true
            prev = v
            i += step
        }
        return false
    }

    private fun samePhysicalContinuation(a: LineBranch, b: LineBranch): Boolean {
        if (abs(a.kmh - b.kmh) >= 3.0) return false
        if (directedAngleDiff(a.outBrg, b.outBrg) > 3.0) return false
        val probeDist = minOf(25.0, a.remainingM, b.remainingM)
        if (probeDist < 2.0) return a.entryPt.distanceTo(b.entryPt) <= 2.0
        val pA = pointAheadAlongBranch(a, probeDist)
        val pB = pointAheadAlongBranch(b, probeDist)
        return pointNearAheadPolyline(pA, b, 2.0) && pointNearAheadPolyline(pB, a, 2.0)
    }

    private fun probeOutBearing(pts: List<LatLng>, entryPt: LatLng, nextIdx: Int, forward: Boolean): Double? {
        if (nextIdx !in pts.indices) return null
        val step = if (forward) 1 else -1
        var probe = nextIdx
        var outPt = pts[probe]
        while (probe + step in pts.indices && entryPt.distanceTo(outPt) < 2.0) {
            probe += step
            outPt = pts[probe]
        }
        if (entryPt.distanceTo(outPt) < 0.5) return null
        return entryPt.bearingTo(outPt)
    }

    private fun projectOntoSegment(p: LatLng, a: LatLng, b: LatLng, lngScaleM: Double): Triple<LatLng, Double, Double> {
        val ax = (a.lng - p.lng) * lngScaleM
        val ay = (a.lat - p.lat) * 111_320.0
        val dx = (b.lng - a.lng) * lngScaleM
        val dy = (b.lat - a.lat) * 111_320.0
        val len = dx * dx + dy * dy
        val t = if (len == 0.0) 0.0 else (-(ax * dx + ay * dy) / len).coerceIn(0.0, 1.0)
        val d = hypot(ax + t * dx, ay + t * dy)
        val proj = LatLng(a.lat + (b.lat - a.lat) * t, a.lng + (b.lng - a.lng) * t)
        return Triple(proj, d, t)
    }

    private fun lineNearPointEnvelope(pts: List<LatLng>, lat: Double, lng: Double): Boolean {
        val epsLat = 0.00015
        val epsLng = 0.00020
        var minLat = Double.POSITIVE_INFINITY
        var maxLat = Double.NEGATIVE_INFINITY
        var minLng = Double.POSITIVE_INFINITY
        var maxLng = Double.NEGATIVE_INFINITY
        for (p in pts) {
            if (p.lat < minLat) minLat = p.lat
            if (p.lat > maxLat) maxLat = p.lat
            if (p.lng < minLng) minLng = p.lng
            if (p.lng > maxLng) maxLng = p.lng
        }
        return lat in (minLat - epsLat)..(maxLat + epsLat) && lng in (minLng - epsLng)..(maxLng + epsLng)
    }

    private fun buildBranchForCandidate(
        curPt: LatLng,
        prevBrg: Double,
        headingDeg: Double,
        cand: MvtLines.Line,
        candFwd: Boolean,
        now: LocalDateTime,
    ): LineBranch? {
        val cPts = cand.points
        if (cPts.size < 2 || !lineNearPointEnvelope(cPts, curPt.lat, curPt.lng)) return null
        val kmh = OsmMaxspeed.fromTags(
            cand.props["maxspeed"], cand.props["maxspeed:forward"], cand.props["maxspeed:backward"],
            cand.props["maxspeed:conditional"], now, candFwd,
        ) ?: return null
        val candStep = if (candFwd) 1 else -1
        val lngScaleM = 111_320.0 * cos(Math.toRadians(curPt.lat))

        var matchK = -1
        var bestVertexD = 6.0001
        for (k in cPts.indices) {
            val d = curPt.distanceTo(cPts[k])
            if (d < bestVertexD) {
                bestVertexD = d
                matchK = k
            }
        }

        var entryPt: LatLng? = null
        var nextIdx = -1
        if (matchK >= 0 && matchK + candStep in cPts.indices) {
            // If curPt already lies past matchK onto the outgoing segment (buffered tile overlap),
            // enter at the projection so we do not step backward and double-count overlap distance.
            val adjIdx = matchK + candStep
            val (proj, d, t) = projectOntoSegment(curPt, cPts[matchK], cPts[adjIdx], lngScaleM)
            if (t > 0.02 && t < 0.99 && d <= TILE_OVERLAP_JOIN_M) {
                entryPt = proj
                nextIdx = adjIdx
            } else {
                entryPt = cPts[matchK]
                nextIdx = adjIdx
            }
        } else {
            // Join buffered overlapping tile fragments or interior T-junction segments by projection.
            var bestSegDist = TILE_OVERLAP_JOIN_M + 1e-6
            var bestProj: LatLng? = null
            var bestNext = -1
            var bestRem = 0.0
            for (s in 0 until cPts.size - 1) {
                val aIdx = if (candFwd) s else s + 1
                val bIdx = if (candFwd) s + 1 else s
                val (proj, d, _) = projectOntoSegment(curPt, cPts[aIdx], cPts[bIdx], lngScaleM)
                if (d > bestSegDist) continue
                val nIdx = if (proj.distanceTo(cPts[bIdx]) < 0.5) bIdx + candStep else bIdx
                if (nIdx !in cPts.indices) continue
                val ePt = if (nIdx == bIdx) proj else cPts[bIdx]
                val rem = remainingPolyMeters(cPts, ePt, nIdx, candFwd)
                if (rem < 2.0) continue
                if (d < bestSegDist - 0.1 || (abs(d - bestSegDist) <= 0.1 && rem > bestRem)) {
                    bestSegDist = d
                    bestProj = ePt
                    bestNext = nIdx
                    bestRem = rem
                }
            }
            entryPt = bestProj
            nextIdx = bestNext
        }

        val resolvedEntry = entryPt ?: return null
        if (nextIdx !in cPts.indices) return null
        val remM = remainingPolyMeters(cPts, resolvedEntry, nextIdx, candFwd)
        if (remM < 2.0) return null
        val outBrg = probeOutBearing(cPts, resolvedEntry, nextIdx, candFwd) ?: return null
        val turnDeg = directedAngleDiff(prevBrg, outBrg)
        if (turnDeg > FREE_DRIVE_NODE_TURN_DEG || directedAngleDiff(headingDeg, outBrg) > FREE_DRIVE_MAX_DRIFT_DEG) {
            return null
        }
        val gapM = curPt.distanceTo(resolvedEntry)
        val stepToEntryM = if (gapM < 0.2) {
            0.0
        } else {
            val approachDiff = directedAngleDiff(prevBrg, curPt.bearingTo(resolvedEntry))
            if (approachDiff <= 90.0) maxOf(0.0, gapM * cos(Math.toRadians(approachDiff))) else 0.0
        }
        return LineBranch(cand, resolvedEntry, nextIdx, candFwd, stepToEntryM, remM, outBrg, kmh)
    }

    private fun dedupBranches(raw: List<LineBranch>, curLine: MvtLines.Line): List<LineBranch> {
        if (raw.size <= 1) return raw
        val kept = ArrayList<LineBranch>(raw.size)
        for (cand in raw) {
            val dupIdx = kept.indexOfFirst { samePhysicalContinuation(it, cand) }
            if (dupIdx < 0) {
                kept += cand
            } else {
                val existing = kept[dupIdx]
                val preferCand = when {
                    existing.line === curLine && cand.line !== curLine -> false
                    cand.line === curLine && existing.line !== curLine -> true
                    else -> cand.remainingM > existing.remainingM
                }
                if (preferCand) kept[dupIdx] = cand
            }
        }
        return kept
    }

    private fun collectOtherBranches(
        curPt: LatLng,
        prevBrg: Double,
        headingDeg: Double,
        curLine: MvtLines.Line,
        curFwd: Boolean,
        near: List<MvtLines.Line>,
        visited: Set<String>,
        now: LocalDateTime,
    ): List<LineBranch> {
        val curSameEndKey = lineVisitKey(curLine.points, !curFwd)
        val out = ArrayList<LineBranch>()
        val seenKeys = HashSet<String>()
        for (cand in near) {
            if (cand === curLine) continue
            val cPts = cand.points
            if (cPts.size < 2) continue
            for (candFwd in listOf(true, false)) {
                val candKey = lineVisitKey(cPts, candFwd)
                if (candKey == curSameEndKey || candKey in visited || !seenKeys.add(candKey)) continue
                buildBranchForCandidate(curPt, prevBrg, headingDeg, cand, candFwd, now)?.let { out += it }
            }
        }
        return out
    }

    private fun collectLinesNear(
        curPt: LatLng,
        prevBrg: Double,
        linesAt: (Double, Double) -> List<MvtLines.Line>,
    ): List<MvtLines.Line> {
        val nearHere = linesAt(curPt.lat, curPt.lng)
        val ahead3 = curPt.destinationPoint(3.0, prevBrg)
        val near3 = linesAt(ahead3.lat, ahead3.lng)
        val ahead12 = curPt.destinationPoint(12.0, prevBrg)
        val near12 = linesAt(ahead12.lat, ahead12.lng)
        if ((near3 === nearHere || near3.isEmpty()) && (near12 === nearHere || near12.isEmpty())) return nearHere
        val merged = ArrayList<MvtLines.Line>(nearHere.size + near3.size + near12.size)
        merged.addAll(nearHere)
        if (near3 !== nearHere && near3.isNotEmpty()) merged.addAll(near3)
        if (near12 !== nearHere && near12 !== near3 && near12.isNotEmpty()) merged.addAll(near12)
        return merged
    }

    internal fun upcomingInLines(
        lat: Double,
        lng: Double,
        headingDeg: Double,
        lookAheadMeters: Double,
        currentLimitKmh: Double?,
        prevPts: List<LatLng>?,
        now: LocalDateTime,
        linesAt: (Double, Double) -> List<MvtLines.Line>,
    ): Pair<Double, Double>? {
        val base = currentLimitKmh ?: return null
        if (lookAheadMeters < 40.0) return null
        val startSnap = snapLine(linesAt(lat, lng), lat, lng, headingDeg, prevPts, now) ?: return null
        var curLine = startSnap.line
        var curFwd = startSnap.forward ?: return null
        var curPt = startSnap.proj
        var nextIdx = if (curFwd) startSnap.segIdx + 1 else startSnap.segIdx
        var prevBrg = headingDeg
        var distM = 0.0
        var pendingKmh: Double? = null
        var pendingAtM = 0.0
        var pendingSpanM = 0.0
        val visited = HashSet<String>()
        visited.add(lineVisitKey(curLine.points, curFwd))

        while (distM <= lookAheadMeters + 30.0 && visited.size <= 24) {
            val step = if (curFwd) 1 else -1
            val pts = curLine.points
            val lineKmh = OsmMaxspeed.fromTags(
                curLine.props["maxspeed"], curLine.props["maxspeed:forward"], curLine.props["maxspeed:backward"],
                curLine.props["maxspeed:conditional"], now, curFwd,
            )
            var switchedAtInterior: LineBranch? = null
            while (nextIdx in pts.indices) {
                val v = pts[nextIdx]
                val segLen = curPt.distanceTo(v)
                if (segLen > 2.0) {
                    val segBrg = curPt.bearingTo(v)
                    if (directedAngleDiff(headingDeg, segBrg) > FREE_DRIVE_MAX_DRIFT_DEG ||
                        directedAngleDiff(prevBrg, segBrg) > FREE_DRIVE_MAX_TURN_DEG
                    ) {
                        return if (pendingKmh != null && pendingSpanM >= 20.0) pendingKmh to pendingAtM else null
                    }
                    prevBrg = segBrg
                }
                if (lineKmh != null && abs(lineKmh - base) >= 3.0) {
                    if (pendingKmh == null || abs(lineKmh - pendingKmh) >= 3.0) {
                        if (distM > lookAheadMeters) return null
                        pendingKmh = lineKmh
                        pendingAtM = maxOf(1.0, distM)
                        pendingSpanM = segLen
                    } else {
                        pendingSpanM += segLen
                    }
                    if (pendingSpanM >= 20.0) return pendingKmh to pendingAtM
                } else {
                    pendingKmh = null
                    pendingSpanM = 0.0
                }
                distM += segLen
                curPt = v
                if (distM > lookAheadMeters + 30.0) break
                val afterIdx = nextIdx + step
                if (afterIdx in pts.indices) {
                    val nearAtV = linesAt(curPt.lat, curPt.lng)
                    val selfRem = remainingPolyMeters(pts, curPt, afterIdx, curFwd)
                    val selfBrg = probeOutBearing(pts, curPt, afterIdx, curFwd)
                    val selfBranch = if (lineKmh != null && selfBrg != null &&
                        directedAngleDiff(prevBrg, selfBrg) <= FREE_DRIVE_NODE_TURN_DEG &&
                        directedAngleDiff(headingDeg, selfBrg) <= FREE_DRIVE_MAX_DRIFT_DEG
                    ) {
                        LineBranch(curLine, curPt, afterIdx, curFwd, 0.0, selfRem, selfBrg, lineKmh)
                    } else null
                    val otherRaw = collectOtherBranches(curPt, prevBrg, headingDeg, curLine, curFwd, nearAtV, visited, now)
                        .filter { b -> selfBranch == null || !samePhysicalContinuation(selfBranch, b) }
                    if (otherRaw.isNotEmpty()) {
                        val allBranches = dedupBranches(listOfNotNull(selfBranch) + otherRaw, curLine)
                        val chosen = allBranches.singleOrNull()
                            ?: return if (pendingKmh != null && pendingSpanM >= 20.0) pendingKmh to pendingAtM else null
                        if (chosen.line !== curLine || chosen.forward != curFwd) {
                            switchedAtInterior = chosen
                            break
                        }
                    }
                }
                nextIdx = afterIdx
            }
            if (distM > lookAheadMeters + 30.0) break
            if (switchedAtInterior != null) {
                curLine = switchedAtInterior.line
                curFwd = switchedAtInterior.forward
                distM += switchedAtInterior.stepToEntryM
                curPt = switchedAtInterior.entryPt
                nextIdx = switchedAtInterior.nextIdx
                visited.add(lineVisitKey(curLine.points, curFwd))
                continue
            }

            val near = collectLinesNear(curPt, prevBrg, linesAt)
            val branches = dedupBranches(
                collectOtherBranches(curPt, prevBrg, headingDeg, curLine, curFwd, near, visited, now),
                curLine,
            )
            val chosen = branches.singleOrNull() ?: break

            curLine = chosen.line
            curFwd = chosen.forward
            distM += chosen.stepToEntryM
            curPt = chosen.entryPt
            nextIdx = chosen.nextIdx
            visited.add(lineVisitKey(curLine.points, curFwd))
        }
        return if (pendingKmh != null && pendingSpanM >= 20.0) pendingKmh to pendingAtM else null
    }

    private fun acquireArchive(uri: String): CachedArchive? {
        val toClose = ArrayList<PmtilesReader.Archive>(1)
        val entry = synchronized(cacheLock) {
            archives[uri]?.let { existing ->
                if (!existing.archive.replaced) {
                    existing.refs++
                    return@synchronized existing
                }
                archives.remove(uri)
                existing.evicted = true
                if (existing.refs == 0) toClose += existing.archive
            }
            val target = uri.removePrefix("pmtiles://")
            val a = when {
                target.startsWith("file://") -> File(target.removePrefix("file://")).takeIf { it.exists() }?.let { PmtilesReader.Archive.file(it) }
                target.startsWith("http") -> http?.let { PmtilesReader.Archive.http(it, target) }
                else -> null
            } ?: return@synchronized null
            if (archives.size > 6) {
                archives.values.forEach { old ->
                    old.evicted = true
                    if (old.refs == 0) toClose += old.archive
                }
                archives.clear()
            }
            CachedArchive(a).also {
                it.refs = 1
                archives[uri] = it
            }
        }
        toClose.forEach { runCatching { it.close() } }
        return entry
    }

    private fun evictArchive(uri: String, entry: CachedArchive) {
        synchronized(cacheLock) {
            if (archives[uri] === entry) archives.remove(uri)
            entry.evicted = true
        }
    }

    private fun releaseArchive(entry: CachedArchive) {
        val toClose = synchronized(cacheLock) {
            entry.refs--
            if (entry.evicted && entry.refs == 0) entry.archive else null
        }
        toClose?.let { runCatching { it.close() } }
    }
}
