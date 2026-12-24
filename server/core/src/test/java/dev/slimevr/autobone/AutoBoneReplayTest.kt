package dev.slimevr.autobone

import dev.slimevr.skeleton.computeDefaultProportionsByBone
import kotlinx.coroutines.test.runTest
import solarxr_protocol.rpc.SkeletonBone
import java.nio.file.Files
import java.nio.file.Path
import java.nio.file.Paths
import kotlin.io.path.listDirectoryEntries
import kotlin.io.path.name
import kotlin.io.path.writeText
import kotlin.math.sqrt
import kotlin.test.Test

private val TORSO = listOf(
	SkeletonBone.NECK,
	SkeletonBone.UPPER_CHEST,
	SkeletonBone.LOWER_CHEST,
	SkeletonBone.UPPER_WAIST,
	SkeletonBone.LOWER_WAIST,
	SkeletonBone.HIP,
)

/**
 * Fits every recording of a local folder and writes a comparison to
 * `build/reports/autobone-replay.txt`. Real recordings are personal data and are never committed,
 * so this does nothing unless `-Pautobone.replayDir=<folder>` is given.
 */
class AutoBoneReplayTest {
	@Test
	fun `replay local recordings`() = runTest {
		val directory = System.getProperty("autobone.replayDir")?.let { Paths.get(it) } ?: return@runTest
		val report = StringBuilder("file                 torso  thigh  shin   hips   arm    height err_cm frames prior_cm\n")
		val fitted = ArrayList<DoubleArray>()

		for (file in directory.listDirectoryEntries("*.jsonl.gz").sortedBy { it.name }) {
			val frames = AutoBoneRecordingFile.read(file)
			val prior = computeDefaultProportionsByBone(frames.first().skeletonHeight)
				.mapKeys { SkeletonBone.valueOf(it.key) }
			val label = file.name.removePrefix("autobone_").removeSuffix(".jsonl.gz")
			try {
				val result = AutoBone.process(frames, currentLengths = prior, prior = prior)
				val lengths = result.lengths
				val row = doubleArrayOf(
					TORSO.sumOf { lengths.getValue(it).toDouble() },
					lengths.getValue(SkeletonBone.UPPER_LEG).toDouble(),
					lengths.getValue(SkeletonBone.LOWER_LEG).toDouble(),
					lengths.getValue(SkeletonBone.HIPS_WIDTH).toDouble(),
					lengths.getValue(SkeletonBone.UPPER_ARM).toDouble(),
					result.height.toDouble(),
				)
				fitted.add(row)
				report.append("%-20s ".format(label))
				row.forEach { report.append("%.3f  ".format(it)) }
				report.append("%.2f   ".format(result.footRmsError * 100f))
				report.append("%-6d ".format(result.diagnostics?.framesUsed))

				// How much the fit follows its starting point: move 4 cm from the shin prior to the
				// thigh and see how much of it shows up in the result (4 = all prior, 0 = all data)
				val shifted = prior +
					(SkeletonBone.UPPER_LEG to prior.getValue(SkeletonBone.UPPER_LEG) + 0.04f) +
					(SkeletonBone.LOWER_LEG to prior.getValue(SkeletonBone.LOWER_LEG) - 0.04f)
				val moved = AutoBone.process(frames, currentLengths = shifted, prior = shifted)
				val shift = moved.lengths.getValue(SkeletonBone.UPPER_LEG) - lengths.getValue(SkeletonBone.UPPER_LEG)
				report.append("%.1f\n".format(shift * 100f))
			} catch (e: Exception) {
				report.append("%-20s refused: %s\n".format(label, e.message))
			}
		}

		if (fitted.isNotEmpty()) {
			val columns = fitted.first().indices
			val mean = columns.map { c -> fitted.sumOf { it[c] } / fitted.size }
			val std = columns.map { c -> sqrt(fitted.sumOf { (it[c] - mean[c]) * (it[c] - mean[c]) } / fitted.size) }
			report.append("\n%-20s ".format("mean (${fitted.size})"))
			mean.forEach { report.append("%.3f  ".format(it)) }
			report.append("\n%-20s ".format("std"))
			std.forEach { report.append("%.3f  ".format(it)) }
			report.append("\n")
		}

		val output: Path = Paths.get("build", "reports", "autobone-replay.txt")
		Files.createDirectories(output.parent)
		output.writeText(report.toString())
	}
}
