package com.iwantriker.lightvr_agent.video

object H264AnnexBParser {
    data class ParsedAccessUnit(
        val sps: ByteArray?,
        val pps: ByteArray?,
        val containsIdr: Boolean,
        val payloadWithoutCsd: ByteArray
    )

    private fun findStartCode(data: ByteArray, from: Int, len: Int): Pair<Int, Int>? {
        var i = from
        while (i + 3 < len) {
            if (data[i].toInt() == 0 && data[i + 1].toInt() == 0) {
                if (data[i + 2].toInt() == 1) {
                    return i to 3
                }
                if (i + 4 < len && data[i + 2].toInt() == 0 && data[i + 3].toInt() == 1) {
                    return i to 4
                }
            }
            i++
        }
        return null
    }

    // Splits an Annex-B frame into optional SPS/PPS config NALs and remaining slice NALs.
    fun parse(data: ByteArray, length: Int = data.size): ParsedAccessUnit {
        var sps: ByteArray? = null
        var pps: ByteArray? = null
        var containsIdr = false
        val sliceRanges = ArrayList<Pair<Int, Int>>(4)

        var first = findStartCode(data, 0, length)
        if (first == null) {
            return ParsedAccessUnit(null, null, false, data.copyOf(length))
        }

        while (first != null) {
            val scStart = first.first
            val scLen = first.second
            val nalStart = scStart + scLen
            if (nalStart >= length) break

            val next = findStartCode(data, nalStart, length)
            val nalEnd = next?.first ?: length
            val nalType = data[nalStart].toInt() and 0x1F

            when (nalType) {
                7 -> sps = data.copyOfRange(scStart, nalEnd)
                8 -> pps = data.copyOfRange(scStart, nalEnd)
                5 -> {
                    containsIdr = true
                    sliceRanges.add(scStart to nalEnd)
                }
                else -> sliceRanges.add(scStart to nalEnd)
            }
            first = next
        }

        val totalSliceLen = sliceRanges.sumOf { it.second - it.first }
        val sliceBytes = ByteArray(totalSliceLen)
        var cursor = 0
        for ((s, e) in sliceRanges) {
            val count = e - s
            System.arraycopy(data, s, sliceBytes, cursor, count)
            cursor += count
        }

        return ParsedAccessUnit(
            sps = sps,
            pps = pps,
            containsIdr = containsIdr,
            payloadWithoutCsd = sliceBytes
        )
    }
}
