package hu.viktornagy.scout

import android.content.Context
import android.content.Intent
import android.os.Bundle
import android.os.Handler
import android.speech.RecognitionListener
import android.speech.RecognizerIntent
import android.speech.SpeechRecognizer

/**
 * Continuous voice-command listening with the built-in Android recogniser.
 * Reuses one recogniser and restarts it after each result/error while active.
 * Reports human-readable status so problems are visible instead of silent.
 * All methods must be called on the main thread.
 */
class VoiceController(
    private val ctx: Context,
    private val onText: (String) -> Unit,
    private val onState: (Boolean) -> Unit,
    private val onStatus: (String) -> Unit
) {
    private var recognizer: SpeechRecognizer? = null
    private val handler = Handler(ctx.mainLooper)
    var active = false
        private set

    fun available() = SpeechRecognizer.isRecognitionAvailable(ctx)

    fun start() {
        if (active) return
        if (!available()) { onStatus("No speech service on this phone (install Google app / Speech Services)"); return }
        active = true
        onState(true)
        val r = SpeechRecognizer.createSpeechRecognizer(ctx)
        recognizer = r
        r.setRecognitionListener(listener)
        listen()
    }

    fun stop() {
        active = false
        onState(false)
        try { recognizer?.cancel() } catch (_: Exception) {}
        try { recognizer?.destroy() } catch (_: Exception) {}
        recognizer = null
    }

    fun toggle() = if (active) stop() else start()

    private fun intent() = Intent(RecognizerIntent.ACTION_RECOGNIZE_SPEECH).apply {
        putExtra(RecognizerIntent.EXTRA_LANGUAGE_MODEL, RecognizerIntent.LANGUAGE_MODEL_FREE_FORM)
        putExtra(RecognizerIntent.EXTRA_LANGUAGE, "hu-HU")
        putExtra(RecognizerIntent.EXTRA_LANGUAGE_PREFERENCE, "hu-HU")
        putExtra(RecognizerIntent.EXTRA_PARTIAL_RESULTS, true)
        putExtra(RecognizerIntent.EXTRA_MAX_RESULTS, 3)
        putExtra(RecognizerIntent.EXTRA_CALLING_PACKAGE, ctx.packageName)
        // no PREFER_OFFLINE: let it use online recognition if no offline pack is installed
    }

    private fun listen() {
        if (!active) return
        try { recognizer?.startListening(intent()) } catch (_: Exception) { restart(600) }
    }

    private fun restart(delayMs: Long) {
        if (!active) return
        handler.postDelayed({ if (active) listen() }, delayMs)
    }

    private val listener = object : RecognitionListener {
        override fun onReadyForSpeech(p0: Bundle?) { onStatus("Listening…") }
        override fun onBeginningOfSpeech() {}
        override fun onPartialResults(b: Bundle?) {
            val l = b?.getStringArrayList(SpeechRecognizer.RESULTS_RECOGNITION)
            if (!l.isNullOrEmpty() && l[0].isNotBlank()) onStatus("…" + l[0])
        }
        override fun onResults(results: Bundle) {
            val list = results.getStringArrayList(SpeechRecognizer.RESULTS_RECOGNITION)
            if (!list.isNullOrEmpty()) {
                // hand every alternative to the matcher (one may contain the keyword)
                list.firstOrNull { it.isNotBlank() }?.let { onText(list.joinToString(" | ")) }
            }
            restart(200)
        }
        override fun onError(error: Int) {
            when (error) {
                SpeechRecognizer.ERROR_NO_MATCH, SpeechRecognizer.ERROR_SPEECH_TIMEOUT -> restart(150)
                SpeechRecognizer.ERROR_RECOGNIZER_BUSY -> { try { recognizer?.cancel() } catch (_: Exception) {}; restart(700) }
                SpeechRecognizer.ERROR_INSUFFICIENT_PERMISSIONS -> { onStatus("Microphone permission needed"); stop() }
                SpeechRecognizer.ERROR_NETWORK, SpeechRecognizer.ERROR_NETWORK_TIMEOUT -> { onStatus("No network for speech (needs an offline pack or Wi-Fi)"); restart(1500) }
                SpeechRecognizer.ERROR_CLIENT -> restart(500)
                else -> restart(500)
            }
        }
        override fun onEndOfSpeech() {}
        override fun onRmsChanged(p0: Float) {}
        override fun onBufferReceived(p0: ByteArray?) {}
        override fun onEvent(p0: Int, p1: Bundle?) {}
    }
}
