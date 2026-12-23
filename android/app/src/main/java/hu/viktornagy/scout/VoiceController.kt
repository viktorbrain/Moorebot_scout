package hu.viktornagy.scout

import android.content.Context
import android.content.Intent
import android.os.Bundle
import android.speech.RecognitionListener
import android.speech.RecognizerIntent
import android.speech.SpeechRecognizer

/**
 * Continuous voice command listening with the built-in Android recogniser.
 * Restarts itself after each result/error while active. Hungarian locale, but the
 * caller matches both Hungarian and English keywords in the returned text.
 * All methods must be called on the main thread.
 */
class VoiceController(
    private val ctx: Context,
    private val onText: (String) -> Unit,
    private val onState: (Boolean) -> Unit
) {
    private var recognizer: SpeechRecognizer? = null
    var active = false
        private set

    fun available() = SpeechRecognizer.isRecognitionAvailable(ctx)

    fun start() {
        if (active) return
        if (!available()) { onText("(speech recognition not available on this device)"); return }
        active = true
        onState(true)
        listenOnce()
    }

    fun stop() {
        active = false
        onState(false)
        recognizer?.destroy()
        recognizer = null
    }

    fun toggle() = if (active) stop() else start()

    private fun listenOnce() {
        if (!active) return
        recognizer?.destroy()
        val r = SpeechRecognizer.createSpeechRecognizer(ctx)
        recognizer = r
        r.setRecognitionListener(object : RecognitionListener {
            override fun onResults(results: Bundle) {
                val list = results.getStringArrayList(SpeechRecognizer.RESULTS_RECOGNITION)
                if (!list.isNullOrEmpty()) onText(list[0])
                restart(250)
            }
            override fun onError(error: Int) {
                // busy / no-match / timeout: just restart while active
                restart(if (error == SpeechRecognizer.ERROR_RECOGNIZER_BUSY) 600 else 300)
            }
            override fun onReadyForSpeech(p0: Bundle?) {}
            override fun onBeginningOfSpeech() {}
            override fun onRmsChanged(p0: Float) {}
            override fun onBufferReceived(p0: ByteArray?) {}
            override fun onEndOfSpeech() {}
            override fun onPartialResults(p0: Bundle?) {}
            override fun onEvent(p0: Int, p1: Bundle?) {}
        })
        val intent = Intent(RecognizerIntent.ACTION_RECOGNIZE_SPEECH).apply {
            putExtra(RecognizerIntent.EXTRA_LANGUAGE_MODEL, RecognizerIntent.LANGUAGE_MODEL_FREE_FORM)
            putExtra(RecognizerIntent.EXTRA_LANGUAGE, "hu-HU")
            putExtra(RecognizerIntent.EXTRA_PARTIAL_RESULTS, false)
            putExtra(RecognizerIntent.EXTRA_MAX_RESULTS, 1)
            putExtra("android.speech.extra.PREFER_OFFLINE", true)
        }
        try { r.startListening(intent) } catch (_: Exception) { restart(500) }
    }

    private fun restart(delayMs: Long) {
        if (!active) return
        android.os.Handler(ctx.mainLooper).postDelayed({ if (active) listenOnce() }, delayMs)
    }
}
