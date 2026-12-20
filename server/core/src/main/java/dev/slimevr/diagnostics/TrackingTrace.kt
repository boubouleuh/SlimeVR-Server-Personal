package dev.slimevr.diagnostics

import dev.slimevr.logging.AppLogger
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineName
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.channels.BufferOverflow
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.launch
import java.io.BufferedWriter
import java.io.FileOutputStream
import java.io.OutputStreamWriter
import java.nio.charset.StandardCharsets
import java.nio.file.Path
import java.time.LocalDateTime
import java.time.format.DateTimeFormatter
import java.util.zip.GZIPOutputStream
import kotlin.io.path.createDirectories

/**
 * Opt-in diagnostics recorder for tracking issues. When enabled, samples the skeleton
 * pipeline (raw tracker inputs, processed inputs and computed bones) into gzipped JSON lines
 * files that can be replayed and analysed offline.
 */
object TrackingTrace {
	var enabled: Boolean = false
	var outputDirectory: Path? = null
	var sampleIntervalMs: Long = 33L
	const val VERSION: Int = 1
}

private const val FILE_PREFIX = "tracking-trace_"
private const val FILE_SUFFIX = ".jsonl.gz"
private const val MAX_FILES = 4
private const val MAX_UNCOMPRESSED_FILE_BYTES = 20_000_000L
private const val FLUSH_EVERY_BYTES = 64 * 1024
private const val META_INTERVAL_NANOS = 5_000_000_000L
private val STAMP_FORMAT: DateTimeFormatter = DateTimeFormatter.ofPattern("yyyy-MM-dd_HH-mm-ss")

class TrackingTraceRecorder(
	private val directory: Path,
	scope: CoroutineScope,
	private val metadataProvider: () -> String,
	private val sampleIntervalMs: Long = TrackingTrace.sampleIntervalMs,
) {
	private val stamp = LocalDateTime.now().format(STAMP_FORMAT)
	private val channel = Channel<String>(capacity = 512, onBufferOverflow = BufferOverflow.DROP_OLDEST)
	private val intervalNanos = sampleIntervalMs * 1_000_000L
	private var lastSampleNanos = System.nanoTime() - intervalNanos
	private var lastMetaNanos = System.nanoTime()

	private var writer: BufferedWriter? = null
	private var fileBytes = 0L
	private var flushBytes = 0L
	private var currentIndex = 0

	private val job = scope.launch(Dispatchers.IO + CoroutineName("TrackingTrace")) {
		try {
			for (line in channel) {
				ensureWriter()
				writeLine(line)
				if (flushBytes >= FLUSH_EVERY_BYTES) {
					writer?.flush()
					flushBytes = 0L
				}
			}
		} catch (e: CancellationException) {
			throw e
		} catch (e: Exception) {
			AppLogger.skeleton.error(e, "Tracking trace writer stopped")
		} finally {
			closeWriter()
		}
	}

	fun describePath(): String = "${directory.toAbsolutePath()}/${FILE_PREFIX}${stamp}_<n>$FILE_SUFFIX"

	/** Returns true once per sample interval, on the caller's thread. */
	fun shouldSample(): Boolean {
		val now = System.nanoTime()
		if (now - lastSampleNanos < intervalNanos) return false
		lastSampleNanos = now
		return true
	}

	fun submit(line: String) {
		channel.trySend(line)
	}

	/** Tracks tracker assignments and proportions changes while recording. */
	fun submitMetaIfDue() {
		val now = System.nanoTime()
		if (now - lastMetaNanos < META_INTERVAL_NANOS) return
		lastMetaNanos = now
		submit(metadataProvider())
	}

	private fun ensureWriter() {
		if (writer != null) return
		openWriter()
	}

	private fun openWriter() {
		directory.createDirectories()
		deleteOldFiles()
		val file = directory.resolve("${FILE_PREFIX}${stamp}_$currentIndex$FILE_SUFFIX")
		val out = GZIPOutputStream(FileOutputStream(file.toFile()), 8192)
		writer = BufferedWriter(OutputStreamWriter(out, StandardCharsets.UTF_8), 8192)
		fileBytes = 0L
		flushBytes = 0L
		// Every file starts with metadata so it can be read on its own
		writeLine(metadataProvider())
	}

	private fun deleteOldFiles() {
		val files = directory.toFile()
			.listFiles { file -> file.isFile && file.name.startsWith(FILE_PREFIX) && file.name.endsWith(FILE_SUFFIX) }
			?.sortedByDescending { it.lastModified() }
			?: return
		files.drop(MAX_FILES - 1).forEach { it.delete() }
	}

	private fun writeLine(line: String) {
		// Rotate before writing so a single file stays bounded
		if (fileBytes >= MAX_UNCOMPRESSED_FILE_BYTES) {
			closeWriter()
			currentIndex++
			openWriter()
		}
		val w = writer ?: return
		w.write(line)
		w.newLine()
		val size = line.length + 1
		fileBytes += size
		flushBytes += size
	}

	private fun closeWriter() {
		val w = writer ?: return
		writer = null
		try {
			w.flush()
			w.close()
		} catch (_: Exception) {
		}
	}
}
