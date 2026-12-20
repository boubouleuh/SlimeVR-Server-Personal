package dev.slimevr.diagnostics

import dev.slimevr.config.SettingsConfigState
import dev.slimevr.config.UserConfigData
import dev.slimevr.skeleton.DEFAULT_SKELETON_STATE
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.runBlocking
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.BufferedReader
import java.io.InputStreamReader
import java.nio.file.Files
import java.util.zip.GZIPInputStream
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

class TrackingTraceTest {
	@Test
	fun `meta and sample are valid json lines`() {
		val meta = TrackingTraceEncoder.buildMetaJson(
			trackerStates = emptyList(),
			settingsData = SettingsConfigState(),
			userData = UserConfigData(),
			nowMs = 1L,
		)
		val sample = TrackingTraceEncoder.buildSampleJson(
			nowMs = 2L,
			tick = 3L,
			state = DEFAULT_SKELETON_STATE,
			rawInputs = DEFAULT_SKELETON_STATE.boneInputs,
			processedInputs = DEFAULT_SKELETON_STATE.boneInputs,
			computed = dev.slimevr.skeleton.bodyPartMap(),
			ikTargets = dev.slimevr.skeleton.bodyPartMap(),
		)
		assertEquals("meta", Json.parseToJsonElement(meta).jsonObject["type"]!!.jsonPrimitive.content)
		assertEquals("sample", Json.parseToJsonElement(sample).jsonObject["type"]!!.jsonPrimitive.content)
	}

	@Test
	fun `recorder writes gzipped json lines to disk`() = runBlocking {
		val directory = Files.createTempDirectory("slimevr-trace-test")
		val scope = CoroutineScope(SupervisorJob() + Dispatchers.Default)
		val recorder = TrackingTraceRecorder(
			directory = directory,
			scope = scope,
			metadataProvider = { "{\"type\":\"meta\"}" },
			sampleIntervalMs = 0L,
		)
		recorder.submit("{\"type\":\"sample\",\"n\":1}")
		val file = waitForTraceFile(directory)
		assertTrue(recorder.describePath().contains("tracking-trace_"))

		val job = scope.coroutineContext[Job]!!
		job.cancel()
		job.join()
		val lines = readLines(file)
		assertTrue(lines.size >= 2, "expected metadata and sample, got $lines")
		assertEquals("meta", Json.parseToJsonElement(lines.first()).jsonObject["type"]!!.jsonPrimitive.content)
		assertTrue(lines.any { it.contains("\"n\":1") }, "sample missing: $lines")
	}

	private fun waitForTraceFile(directory: java.nio.file.Path): java.nio.file.Path {
		val deadline = System.currentTimeMillis() + 5000
		while (System.currentTimeMillis() < deadline) {
			val files = directory.toFile().listFiles { f -> f.isFile && f.name.endsWith(".jsonl.gz") }.orEmpty()
			if (files.isNotEmpty() && files[0].length() > 0) return files[0].toPath()
			Thread.sleep(20)
		}
		error("trace file was not created in $directory")
	}

	private fun readLines(file: java.nio.file.Path): List<String> = GZIPInputStream(Files.newInputStream(file)).use { input ->
		BufferedReader(InputStreamReader(input)).readLines()
	}
}
