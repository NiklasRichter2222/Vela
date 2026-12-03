package app.vela.core.data

import net.osmand.binary.BinaryMapRouteReaderAdapter
import net.osmand.binary.RouteDataObject
import net.osmand.util.MapUtils
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class ObfSpeedLimitMatchTest {
    private fun roadWithPoints(
        id: Long,
        coords: List<Pair<Double, Double>>,
        name: String? = null,
        highway: String = "primary",
    ): RouteDataObject {
        val r = RouteDataObject(BinaryMapRouteReaderAdapter.RouteRegion())
        r.id = id
        r.pointsX = IntArray(coords.size) { MapUtils.get31TileNumberX(coords[it].second) }
        r.pointsY = IntArray(coords.size) { MapUtils.get31TileNumberY(coords[it].first) }
        r.region.initRouteEncodingRule(0, "highway", highway)
        r.types = intArrayOf(0)
        if (name != null) {
            r.names = gnu.trove.map.hash.TIntObjectHashMap<String>().apply { put(0, name) }
            r.nameIds = intArrayOf(0)
        }
        return r
    }

    @Test
    fun matchDirectionHonorsHeadingAndOneway() {
        // Northbound segment (0 deg) on a two-way road: accepts north (forward) and south (backward), rejects cross-street.
        assertEquals(true, ObfRouteEngine.matchDirection(10.0, 0.0, 0))
        assertEquals(false, ObfRouteEngine.matchDirection(185.0, 0.0, 0))
        assertNull(ObfRouteEngine.matchDirection(90.0, 0.0, 0))

        // Forward one-way road rejects driving opposite its direction.
        assertEquals(true, ObfRouteEngine.matchDirection(15.0, 0.0, 1))
        assertNull(ObfRouteEngine.matchDirection(180.0, 0.0, 1))

        // Reverse one-way road rejects forward heading and accepts reverse heading.
        assertNull(ObfRouteEngine.matchDirection(0.0, 0.0, -1))
        assertEquals(false, ObfRouteEngine.matchDirection(180.0, 0.0, -1))
    }

    @Test
    fun roadsConnected31DistinguishesJunctionFromOverpass() {
        val northA = roadWithPoints(1L, listOf(38.5500 to -121.7400, 38.5510 to -121.7400))
        val northB = roadWithPoints(2L, listOf(38.5510 to -121.7400, 38.5520 to -121.7400))
        val overpass = roadWithPoints(3L, listOf(38.5505 to -121.7410, 38.5505 to -121.7390))

        assertTrue(ObfRouteEngine.roadsConnected31(northA, northB))
        assertFalse(ObfRouteEngine.roadsConnected31(northA, overpass))
    }

    @Test
    fun interiorShallowForkStopsWhileSlipRampAndSideStreetDisambiguate() {
        val mainUnnamed = roadWithPoints(
            1L,
            listOf(38.5500 to -121.7400, 38.5510 to -121.7400, 38.5530 to -121.7400),
        )
        val shallowFork = roadWithPoints(
            2L,
            listOf(38.5510 to -121.7400, 38.5530 to -121.7393), // ~15 deg east fork at interior vertex 1
        )
        val crossStreet = roadWithPoints(
            3L,
            listOf(38.5510 to -121.7400, 38.5510 to -121.7380), // 90 deg east side street at interior vertex 1
        )
        val vx = mainUnnamed.getPoint31XTile(1)
        val vy = mainUnnamed.getPoint31YTile(1)

        // Ambiguous interior shallow fork stops (null).
        assertNull(
            ObfRouteEngine.chooseJunctionBranch31(
                curRoad = mainUnnamed, curFwd = true, selfVertexIdx = 1,
                curX = vx, curY = vy, prevBrg = 0.0, headingDeg = 0.0,
                candRoads = listOf(shallowFork), visited = emptySet(), onewayOf = { 0 },
            ),
        )

        // 90-degree cross street is ignored and keeps walking the current road.
        val pastSide = ObfRouteEngine.chooseJunctionBranch31(
            curRoad = mainUnnamed, curFwd = true, selfVertexIdx = 1,
            curX = vx, curY = vy, prevBrg = 0.0, headingDeg = 0.0,
            candRoads = listOf(crossStreet), visited = emptySet(), onewayOf = { 0 },
        )
        assertEquals(1L, pastSide?.road?.id)

        // Named/primary main road with primary_link slip ramp disambiguates in favor of the main road.
        val slipRamp = roadWithPoints(
            4L,
            listOf(38.5510 to -121.7400, 38.5530 to -121.7393), // ~15 deg east slip ramp
            highway = "primary_link",
        )
        val chosenMain = ObfRouteEngine.chooseJunctionBranch31(
            curRoad = mainUnnamed, curFwd = true, selfVertexIdx = 1,
            curX = vx, curY = vy, prevBrg = 0.0, headingDeg = 0.0,
            candRoads = listOf(slipRamp), visited = emptySet(), onewayOf = { 0 },
        )
        assertEquals(1L, chosenMain?.road?.id)
    }
}
