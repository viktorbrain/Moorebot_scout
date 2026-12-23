package hu.viktornagy.scout

import android.media.AudioAttributes
import android.media.AudioFormat
import android.media.AudioTrack
import android.media.MediaCodec
import android.media.MediaCodecInfo
import android.media.MediaFormat
import java.nio.ByteBuffer
import java.nio.ByteOrder

/**
 * Plays the robot's microphone: subscribes to /CoreNode/aac (roller_eye/frame carrying AAC,
 * 16 kHz mono), decodes with MediaCodec and plays through AudioTrack.
 *
 * roller_eye/frame layout (packed, little-endian):
 *   seq u32 | stamp u64 | session u32 | type i8 | oseq u32 | par1..par4 i32 | data(u32 len + bytes)
 *   -> type at 16, par1(sampleRate) at 21, par3(channels) at 29, data len at 37, data at 41.
 */
class AudioListener(
    private val makeSub: () -> Subscription,
    private val onStatus: (String) -> Unit
) {
    @Volatile private var running = false
    private var thread: Thread? = null

    fun start() {
        if (running) return
        running = true
        thread = Thread({ loop() }, "scout-listen").apply { isDaemon = true; start() }
    }

    fun stop() {
        running = false
        thread?.interrupt()
        thread = null
    }

    private val freqTable = intArrayOf(96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000, 7350)

    private fun csd(sampleRate: Int, channels: Int): ByteArray {
        var idx = freqTable.indexOf(sampleRate)
        if (idx < 0) idx = 8 // default 16 kHz
        val cfg = (2 shl 11) or (idx shl 7) or (channels shl 3) // AAC-LC
        return byteArrayOf((cfg shr 8).toByte(), (cfg and 0xFF).toByte())
    }

    private fun loop() {
        var codec: MediaCodec? = null
        var track: AudioTrack? = null
        try {
            makeSub().use { sub ->
                while (running) {
                    val d = try { sub.next() } catch (e: Exception) { if (running) onStatus("Audio stream ended"); break }
                    if (d.size < 41) continue
                    val bb = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN)
                    if (d[16].toInt() != 2) continue // not AUDIO_STREAM_AAC
                    val sr = bb.getInt(21).let { if (it in 8000..48000) it else 16000 }
                    val ch = bb.getInt(29).let { if (it in 1..2) it else 1 }
                    val len = bb.getInt(37)
                    if (len <= 0 || 41 + len > d.size) continue
                    var aac = d.copyOfRange(41, 41 + len)
                    // strip an ADTS header if present (syncword 0xFFF)
                    if (aac.size > 9 && (aac[0].toInt() and 0xFF) == 0xFF && (aac[1].toInt() and 0xF0) == 0xF0) {
                        val hdr = if (aac[1].toInt() and 0x01 == 1) 7 else 9
                        aac = aac.copyOfRange(hdr, aac.size)
                    }
                    if (aac.isEmpty()) continue
                    if (codec == null) {
                        codec = makeCodec(sr, ch)
                        track = makeTrack(sr, ch).also { it.play() }
                        onStatus("Listening to robot ($sr Hz)")
                    }
                    feed(codec!!, track!!, aac)
                }
            }
        } catch (e: Exception) {
            if (running) onStatus("Listen error: ${e.message}")
        } finally {
            try { codec?.stop(); codec?.release() } catch (_: Exception) {}
            try { track?.stop(); track?.release() } catch (_: Exception) {}
        }
    }

    private fun makeCodec(sr: Int, ch: Int): MediaCodec {
        val fmt = MediaFormat.createAudioFormat(MediaFormat.MIMETYPE_AUDIO_AAC, sr, ch)
        fmt.setInteger(MediaFormat.KEY_AAC_PROFILE, MediaCodecInfo.CodecProfileLevel.AACObjectLC)
        fmt.setByteBuffer("csd-0", ByteBuffer.wrap(csd(sr, ch)))
        val c = MediaCodec.createDecoderByType(MediaFormat.MIMETYPE_AUDIO_AAC)
        c.configure(fmt, null, null, 0)
        c.start()
        return c
    }

    private fun makeTrack(sr: Int, ch: Int): AudioTrack {
        val chMask = if (ch == 2) AudioFormat.CHANNEL_OUT_STEREO else AudioFormat.CHANNEL_OUT_MONO
        val min = AudioTrack.getMinBufferSize(sr, chMask, AudioFormat.ENCODING_PCM_16BIT)
        return AudioTrack.Builder()
            .setAudioAttributes(
                AudioAttributes.Builder()
                    .setUsage(AudioAttributes.USAGE_MEDIA)
                    .setContentType(AudioAttributes.CONTENT_TYPE_SPEECH)
                    .build()
            )
            .setAudioFormat(
                AudioFormat.Builder()
                    .setEncoding(AudioFormat.ENCODING_PCM_16BIT)
                    .setSampleRate(sr)
                    .setChannelMask(chMask)
                    .build()
            )
            .setBufferSizeInBytes(maxOf(min * 2, 8192))
            .setTransferMode(AudioTrack.MODE_STREAM)
            .build()
    }

    private fun feed(codec: MediaCodec, track: AudioTrack, aac: ByteArray) {
        val inIdx = codec.dequeueInputBuffer(10000)
        if (inIdx >= 0) {
            val ib = codec.getInputBuffer(inIdx)
            ib?.clear(); ib?.put(aac)
            codec.queueInputBuffer(inIdx, 0, aac.size, System.nanoTime() / 1000, 0)
        }
        val info = MediaCodec.BufferInfo()
        var outIdx = codec.dequeueOutputBuffer(info, 10000)
        while (outIdx >= 0) {
            val ob = codec.getOutputBuffer(outIdx)
            if (ob != null && info.size > 0) {
                val pcm = ByteArray(info.size)
                ob.get(pcm); ob.clear()
                track.write(pcm, 0, pcm.size)
            }
            codec.releaseOutputBuffer(outIdx, false)
            outIdx = codec.dequeueOutputBuffer(info, 0)
        }
    }
}
