package com.iwantriker.lightvr_agent.video

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class H264AnnexBParserTest {

    @Test
    fun extractsSpsPpsAndIdrFrom4ByteAnnexB() {
        val frame = byteArrayOf(
            0, 0, 0, 1, 0x67, 0x42, 0x00, 0x1E, // SPS (type 7)
            0, 0, 0, 1, 0x68, 0xCE.toByte(), 0x3C, // PPS (type 8)
            0, 0, 0, 1, 0x65, 0x88.toByte(), 0x84.toByte(), 0x21 // IDR (type 5)
        )
        val parsed = H264AnnexBParser.parse(frame)
        assertNotNull(parsed.sps)
        assertNotNull(parsed.pps)
        assertTrue(parsed.containsIdr)
        assertArrayEquals(byteArrayOf(0, 0, 0, 1, 0x67, 0x42, 0x00, 0x1E), parsed.sps)
        assertArrayEquals(byteArrayOf(0, 0, 0, 1, 0x68, 0xCE.toByte(), 0x3C), parsed.pps)
        assertArrayEquals(byteArrayOf(0, 0, 0, 1, 0x65, 0x88.toByte(), 0x84.toByte(), 0x21), parsed.payloadWithoutCsd)
    }

    @Test
    fun parsesNonIdrPFrameWith3ByteStartCode() {
        val pFrame = byteArrayOf(0, 0, 1, 0x41, 0x9A.toByte(), 0x12, 0x34)
        val parsed = H264AnnexBParser.parse(pFrame)
        assertNull(parsed.sps)
        assertNull(parsed.pps)
        assertFalse(parsed.containsIdr)
        assertArrayEquals(pFrame, parsed.payloadWithoutCsd)
    }
}
