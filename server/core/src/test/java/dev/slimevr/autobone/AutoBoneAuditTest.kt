package dev.slimevr.autobone

import dev.slimevr.buildTestSettings
import dev.slimevr.skeleton.BONE_SPECS
import dev.slimevr.skeleton.BodyPartMap
import dev.slimevr.skeleton.bodyPartMap
import dev.slimevr.skeleton.computeDefaultProportionsByBone
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import kotlinx.coroutines.test.runTest
import solarxr_protocol.datatypes.BodyPart
import solarxr_protocol.rpc.SkeletonBone
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.ln
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.random.Random
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFailsWith
import kotlin.test.assertTrue

private const val AUDIT_HEIGHT = 1.6f

private val AUDIT_CHAIN_PARTS = listOf(
	BodyPart.NECK,
	BodyPart.UPPER_CHEST,
	BodyPart.LOWER_CHEST,
	BodyPart.UPPER_WAIST,
	BodyPart.LOWER_WAIST,
	BodyPart.HIP,
	BodyPart.LEFT_UPPER_LEG,
	BodyPart.LEFT_LOWER_LEG,
	BodyPart.RIGHT_UPPER_LEG,
	BodyPart.RIGHT_LOWER_LEG,
)

private fun auditDefaultLengths(): Map<SkeletonBone, Float> = computeDefaultProportionsByBone(AUDIT_HEIGHT).mapKeys { SkeletonBone.valueOf(it.key) }

private fun auditTruth(): Map<SkeletonBone, Float> {
	val base = auditDefaultLengths().toMutableMap()
	val factors = mapOf(
		SkeletonBone.NECK to 1.12f,
		SkeletonBone.UPPER_CHEST to 0.93f,
		SkeletonBone.LOWER_CHEST to 1.08f,
		SkeletonBone.UPPER_WAIST to 0.95f,
		SkeletonBone.LOWER_WAIST to 1.10f,
		SkeletonBone.HIP to 1.15f,
		SkeletonBone.HIPS_WIDTH to 1.10f,
		SkeletonBone.UPPER_LEG to 1.06f,
		SkeletonBone.LOWER_LEG to 0.96f,
	)
	for ((bone, factor) in factors) base[bone] = base.getValue(bone) * factor
	return base
}

private fun auditIdentityPose(): Map<BodyPart, Quaternion> = AUDIT_CHAIN_PARTS.associateWith { Quaternion.IDENTITY }

private fun auditLocalRotation(rng: Random, amplitude: Float): Quaternion {
	val rx = (rng.nextFloat() * 2f - 1f) * amplitude
	val ry = (rng.nextFloat() * 2f - 1f) * amplitude * 0.5f
	val rz = (rng.nextFloat() * 2f - 1f) * amplitude * 0.5f
	return Quaternion.rotationAroundXAxis(rx) *
		Quaternion.rotationAroundYAxis(ry) *
		Quaternion.rotationAroundZAxis(rz)
}

private fun auditSymmetricPose(rng: Random, amplitude: Float): Map<BodyPart, Quaternion> {
	val world = HashMap<BodyPart, Quaternion>()
	world[BodyPart.HEAD] = Quaternion.IDENTITY
	var parent = Quaternion.IDENTITY
	for (part in listOf(
		BodyPart.NECK,
		BodyPart.UPPER_CHEST,
		BodyPart.LOWER_CHEST,
		BodyPart.UPPER_WAIST,
		BodyPart.LOWER_WAIST,
	)) {
		parent *= auditLocalRotation(rng, amplitude)
		world[part] = parent
	}
	world[BodyPart.HIP] = Quaternion.IDENTITY
	val upper = auditLocalRotation(rng, amplitude)
	world[BodyPart.LEFT_UPPER_LEG] = upper
	world[BodyPart.RIGHT_UPPER_LEG] = upper
	val lower = upper * auditLocalRotation(rng, amplitude)
	world[BodyPart.LEFT_LOWER_LEG] = lower
	world[BodyPart.RIGHT_LOWER_LEG] = lower
	return world
}

private fun auditBuildFrame(
	world: Map<BodyPart, Quaternion>,
	headPosition: Vector3,
	floorLevel: Float = 0f,
	liftedLeg: BodyPart? = null,
): AutoBoneFrame {
	val bones: BodyPartMap<RecordedBone> = bodyPartMap()
	for (part in AutoBone.CHAIN_PARTS) {
		val lifted = part == liftedLeg
		bones[part] = RecordedBone(
			rotation = world[part] ?: Quaternion.IDENTITY,
			acceleration = if (lifted) Vector3(5f, 0f, 0f) else Vector3.ZERO,
			position = if (part == BodyPart.HEAD) headPosition else null,
			isRotationActive = true,
			isAccelerationActive = lifted,
			isPositionActive = part == BodyPart.HEAD,
		)
	}
	return AutoBoneFrame(floorLevel = floorLevel, skeletonHeight = AUDIT_HEIGHT, bones = bones)
}

private fun auditPlantedFrame(world: Map<BodyPart, Quaternion>, truth: Map<SkeletonBone, Float>): AutoBoneFrame {
	val probe = auditBuildFrame(world, Vector3.ZERO)
	val skeleton = AutoBone.chainSkeleton(probe, truth)
	val leftY = skeleton.getValue(BodyPart.LEFT_LOWER_LEG).tailPosition.y
	val rightY = skeleton.getValue(BodyPart.RIGHT_LOWER_LEG).tailPosition.y
	val headY = -min(leftY, rightY)
	val liftedLeg = when {
		rightY - leftY > 0.005f -> BodyPart.RIGHT_LOWER_LEG
		leftY - rightY > 0.005f -> BodyPart.LEFT_LOWER_LEG
		else -> null
	}
	return auditBuildFrame(world, Vector3(0f, headY, 0f), 0f, liftedLeg)
}

private fun auditPlantedRecording(
	truth: Map<SkeletonBone, Float>,
	frameCount: Int,
	seed: Int,
): List<AutoBoneFrame> {
	val rng = Random(seed)
	return (0 until frameCount).map { index ->
		val world = if (index % 5 == 0) auditIdentityPose() else auditSymmetricPose(rng, 1.0f)
		auditPlantedFrame(world, truth)
	}
}

private fun gaussian(rng: Random): Double {
	val u1 = rng.nextDouble().coerceIn(1e-12, 1.0)
	val u2 = rng.nextDouble()
	return sqrt(-2.0 * ln(u1)) * cos(2.0 * PI * u2)
}

private fun auditAddNoise(frames: List<AutoBoneFrame>, rotationSigmaRad: Float, positionSigma: Float, seed: Int): List<AutoBoneFrame> {
	val rng = Random(seed)
	return frames.map { frame ->
		val bones: BodyPartMap<RecordedBone> = bodyPartMap()
		for ((part, rec) in frame.bones) {
			val noisyRotation = if (part != BodyPart.HEAD && rec.isRotationActive) {
				val delta = Quaternion.fromRotationVector(
					Vector3(
						(gaussian(rng) * rotationSigmaRad).toFloat(),
						(gaussian(rng) * rotationSigmaRad).toFloat(),
						(gaussian(rng) * rotationSigmaRad).toFloat(),
					),
				)
				delta * rec.rotation
			} else {
				rec.rotation
			}
			val noisyPosition = rec.position?.let { p ->
				Vector3(
					p.x + (gaussian(rng) * positionSigma).toFloat(),
					p.y + (gaussian(rng) * positionSigma).toFloat(),
					p.z + (gaussian(rng) * positionSigma).toFloat(),
				)
			}
			bones[part] = rec.copy(rotation = noisyRotation, position = noisyPosition, isPositionActive = rec.isPositionActive && noisyPosition != null)
		}
		frame.copy(bones = bones)
	}
}

private fun auditFalseContactFrame(truth: Map<SkeletonBone, Float>, rng: Random): AutoBoneFrame {
	val world = auditSymmetricPose(rng, 0.25f).toMutableMap()
	val tilt = (30f + 20f * rng.nextFloat()) * (PI / 180.0).toFloat()
	world[BodyPart.RIGHT_LOWER_LEG] = Quaternion.rotationAroundXAxis(-tilt)
	val frame = auditPlantedFrame(world, truth)
	// The foot is actually above the floor, but the accelerometer reports it as still and flat.
	val bones: BodyPartMap<RecordedBone> = bodyPartMap()
	for ((part, rec) in frame.bones) {
		bones[part] = rec.copy(acceleration = Vector3.ZERO, isAccelerationActive = false)
	}
	return frame.copy(bones = bones)
}

private fun auditFalseContactRecording(truth: Map<SkeletonBone, Float>, frameCount: Int, seed: Int): List<AutoBoneFrame> {
	val rng = Random(seed)
	return (0 until frameCount).map { auditFalseContactFrame(truth, rng) }
}

private fun auditReport(
	scenario: String,
	truth: Map<SkeletonBone, Float>,
	prior: Map<SkeletonBone, Float>,
	result: AutoBoneResult,
) {
	val diagnostics = result.diagnostics
	var sq = 0.0
	var worst = 0.0
	var worstBone = ""
	for (bone in AutoBone.ADJUSTABLE_BONES) {
		val expected = truth.getValue(bone)
		val actual = result.lengths.getValue(bone)
		val errMm = (actual - expected) * 1000f
		val stdMm = (diagnostics?.posteriorStd?.get(bone) ?: Float.NaN) * 1000f
		val priorErrMm = (prior.getValue(bone) - expected) * 1000f
		println(
			"AUDIT $scenario ${bone.name} err_mm=%.2f prior_err_mm=%.2f std_mm=%.2f".format(errMm, priorErrMm, stdMm),
		)
		sq += errMm.toDouble() * errMm.toDouble()
		if (kotlin.math.abs(errMm).toDouble() > worst) {
			worst = kotlin.math.abs(errMm).toDouble()
			worstBone = bone.name
		}
	}
	val rms = sqrt(sq / AutoBone.ADJUSTABLE_BONES.size)
	println(
		"AUDIT_SUMMARY $scenario rms_mm=%.2f max_mm=%.2f max_bone=%s foot_rms_mm=%.2f".format(
			rms,
			worst,
			worstBone,
			result.footRmsError * 1000f,
		),
	)
	if (diagnostics != null) {
		println(
			"AUDIT_DIAG $scenario constrained=${diagnostics.constrainedBones.map { it.name }.sorted()} " +
				"clamped=${diagnostics.clampedBones.map { it.name }.sorted()} " +
				"foot_rows=${diagnostics.footRows} position_rows=${diagnostics.positionRows}",
		)
	}
}

class AutoBoneReviewTest {
	@Test
	fun `fit with most foot rows rejected is rejected instead of reporting zero error`() = runTest {
		val truth = auditTruth()
		val prior = auditDefaultLengths()
		val base = auditPlantedRecording(truth, frameCount = 300, seed = 13)
		// Conflicting contacts: the head height is alternately too high and too low, so the ankle
		// rows disagree by 24 cm and all get rejected, while the both-ankles-difference rows stay
		// near zero. The fit must not report a near-zero foot error and succeed.
		val frames = base.mapIndexed { index, frame ->
			val dy = if (index % 2 == 0) 0.12f else -0.12f
			val bones: BodyPartMap<RecordedBone> = bodyPartMap()
			for ((part, rec) in frame.bones) {
				bones[part] = if (part == BodyPart.HEAD) {
					rec.copy(position = (rec.position ?: Vector3.ZERO) + Vector3(0f, dy, 0f))
				} else {
					rec
				}
			}
			frame.copy(bones = bones)
		}

		assertFailsWith<IllegalStateException> {
			AutoBone.process(frames, currentLengths = prior, prior = prior)
		}
	}

	@Test
	fun `frames with an imputed upper chest rotation do not bias the fit`() = runTest {
		val truth = auditTruth()
		val prior = auditDefaultLengths()
		val good = auditPlantedRecording(truth, frameCount = 300, seed = 5)
		// These frames were planted with a 40 degree forward-bent upper chest, then the chest
		// tracker is dropped: the recorded/imputed rotation is upright instead. Using it as if it
		// were measured makes the whole body 4 cm too tall and drags the fitted lengths down.
		val bentWorld = auditIdentityPose().toMutableMap()
		bentWorld[BodyPart.UPPER_CHEST] = Quaternion.rotationAroundXAxis(-40f * (PI / 180.0).toFloat())
		val badTemplate = auditPlantedFrame(bentWorld, truth)
		val bad = (0 until 600).map {
			val bones: BodyPartMap<RecordedBone> = bodyPartMap()
			for ((part, rec) in badTemplate.bones) {
				bones[part] = if (part == BodyPart.UPPER_CHEST) {
					rec.copy(rotation = Quaternion.IDENTITY, isRotationActive = false)
				} else {
					rec
				}
			}
			badTemplate.copy(bones = bones)
		}
		val frames = (good + bad).shuffled(Random(7))

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		auditReport("review_imputed_boundary_torso", truth, prior, result)
		for (bone in AutoBone.ADJUSTABLE_BONES) {
			if (bone == SkeletonBone.HIPS_WIDTH) continue
			val expected = truth.getValue(bone)
			assertEquals(expected, result.lengths.getValue(bone), expected * 0.03f, bone.name)
		}
	}

	@Test
	fun `frames with an imputed hip rotation are not used as foot contacts`() = runTest {
		val truth = auditTruth()
		val prior = auditDefaultLengths()
		val frames = auditPlantedRecording(truth, frameCount = 60, seed = 5).map { frame ->
			val bones: BodyPartMap<RecordedBone> = bodyPartMap()
			for ((part, rec) in frame.bones) {
				bones[part] = if (part == BodyPart.HIP) rec.copy(isRotationActive = false) else rec
			}
			frame.copy(bones = bones)
		}

		assertFailsWith<IllegalArgumentException> {
			AutoBone.process(frames, currentLengths = prior, prior = prior)
		}
	}

	@Test
	fun `clamped bones are reported as clamped instead of well determined`() = runTest {
		val prior = auditDefaultLengths()
		val neckMax = BONE_SPECS.getValue(SkeletonBone.NECK).max
		val truth = prior + (SkeletonBone.NECK to neckMax + 0.02f)
		val frames = auditPlantedRecording(truth, frameCount = 600, seed = 5)

		val result = AutoBone.process(frames, currentLengths = prior, prior = truth)

		assertEquals(neckMax, result.lengths.getValue(SkeletonBone.NECK), 1e-4f, "NECK")
		val diagnostics = result.diagnostics
		assertTrue(diagnostics != null)
		assertTrue(SkeletonBone.NECK in diagnostics.clampedBones, "NECK should be reported as clamped")
		val neckStd = diagnostics.posteriorStd.getValue(SkeletonBone.NECK)
		assertTrue(
			neckStd > 0.001f,
			"NECK was clamped, its posterior std (${neckStd} m) must not look well determined",
		)
	}

	@Test
	fun `tiny rotation noise does not mark an unobservable bone as constrained`() = runTest {
		val truth = auditTruth()
		val prior = auditDefaultLengths()
		val clean = auditPlantedRecording(truth, frameCount = 600, seed = 7)
		val frames = auditAddNoise(
			clean,
			rotationSigmaRad = 0.02f * (PI / 180.0).toFloat(),
			positionSigma = 0f,
			seed = 99,
		)

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)
		val diagnostics = requireNotNull(result.diagnostics)

		assertTrue(SkeletonBone.UPPER_LEG in diagnostics.constrainedBones, "UPPER_LEG is constrained by the floor rows")
		assertTrue(SkeletonBone.LOWER_LEG in diagnostics.constrainedBones, "LOWER_LEG is constrained by the floor rows")
		// With an upright pelvis the hip width cannot be seen by the floor rows; the tiny random
		// pelvis tilt is sensor noise and carries far less information than the prior.
		assertTrue(
			SkeletonBone.HIPS_WIDTH !in diagnostics.constrainedBones,
			"HIPS_WIDTH has only noise-level information and should not be reported as constrained",
		)
	}

	@Test
	fun `tentative frames are screened against a robust reliable fit`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(prior, mapOf(SkeletonBone.UPPER_LEG to 1.04f, SkeletonBone.UPPER_CHEST to 0.95f))
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false)

		// Reliable upright frames (torso straight): they constrain the total height but cannot
		// separate thigh from shin. Head yaw varies only to keep the pose subsampling from
		// collapsing them into one sample.
		val upright = (0 until 400).map { index ->
			recording.frame(
				truePose(
					truth,
					Quaternion.IDENTITY,
					Quaternion.IDENTITY,
					0f,
					0f,
					headRotation = spinY((index * 7f) % 360f),
				),
			)
		}
		// A minority of false contacts: the whole body sits above (or below) the floor reported
		// by the feet, which still look planted and flat. Most disagree upward and a few downward
		// so no single length change can explain them all.
		val falseContacts = (0 until 250).map { index ->
			val dy = if (index < 200) 0.25f else -0.10f
			val frame = recording.frame(
				truePose(
					truth,
					Quaternion.IDENTITY,
					Quaternion.IDENTITY,
					0f,
					0f,
					headRotation = spinY((index * 7f) % 360f),
				),
			)
			val bones: BodyPartMap<RecordedBone> = bodyPartMap()
			for ((part, rec) in frame.bones) {
				bones[part] = if (part == BodyPart.HEAD) {
					rec.copy(position = (rec.position ?: Vector3.ZERO) + Vector3(0f, dy, 0f))
				} else {
					rec
				}
			}
			frame.copy(bones = bones)
		}
		// Tentative sitting frames (bent torso, bent knees) are the ones that separate thigh from
		// shin; only the deep part of the sit cycle is kept so every frame stays tentative.
		val sitting = (0 until 400).map { index ->
			val cycle = 0.25f + 0.5f * index / 399f
			recording.frame(sittingPose(cycle / 3f, truth))
		}
		val frames = (upright + falseContacts + sitting).shuffled(Random(61))

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)
		auditReport("review_tentative_robust_filter", truth, prior, result)

		assertEquals(truth.getValue(SkeletonBone.UPPER_LEG), result.lengths.getValue(SkeletonBone.UPPER_LEG), 0.008f, "UPPER_LEG")
		assertEquals(truth.getValue(SkeletonBone.LOWER_LEG), result.lengths.getValue(SkeletonBone.LOWER_LEG), 0.008f, "LOWER_LEG")
	}

	@Test
	fun `seventy percent false contacts are rejected even with inlier ankle difference rows`() = runTest {
		val truth = auditTruth()
		val prior = auditDefaultLengths()
		val base = auditPlantedRecording(truth, frameCount = 500, seed = 17)
		// 30% clean frames, 70% false contacts where the whole body is shifted off the floor by
		// +/-10 cm (both feet equally, so the left-right ankle difference rows stay near zero).
		val frames = base.mapIndexed { index, frame ->
			if (index % 10 < 3) {
				frame
			} else {
				val dy = if ((index / 10) % 2 == 0) 0.10f else -0.10f
				val bones: BodyPartMap<RecordedBone> = bodyPartMap()
				for ((part, rec) in frame.bones) {
					bones[part] = if (part == BodyPart.HEAD) {
						rec.copy(position = (rec.position ?: Vector3.ZERO) + Vector3(0f, dy, 0f))
					} else {
						rec
					}
				}
				frame.copy(bones = bones)
			}
		}

		assertFailsWith<IllegalStateException> {
			AutoBone.process(frames, currentLengths = prior, prior = prior)
		}
	}

	@Test
	fun `similar frames keep the one with the best foot contact`() = runTest {
		val prior = auditDefaultLengths()
		val settled = auditPlantedFrame(auditIdentityPose(), prior)
		fun withFootAcceleration(frame: AutoBoneFrame, acceleration: Vector3): AutoBoneFrame {
			val bones: BodyPartMap<RecordedBone> = bodyPartMap()
			for ((part, rec) in frame.bones) {
				bones[part] = if (part == BodyPart.LEFT_LOWER_LEG || part == BodyPart.RIGHT_LOWER_LEG) {
					rec.copy(acceleration = acceleration, isAccelerationActive = true)
				} else {
					rec
				}
			}
			return frame.copy(bones = bones)
		}
		// The foot lands moving (planted weight far below MIN_CONTACT_WEIGHT) then stays still:
		// all frames are the same pose, so only the settled frames have usable contacts.
		val moving = withFootAcceleration(settled, Vector3(5f, 0f, 0f))
		val still = withFootAcceleration(settled, Vector3.ZERO)
		val frames = List(3) { moving } + List(10) { still }

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		assertTrue(requireNotNull(result.diagnostics).footRows > 0, "the settled contact rows were lost")
		assertTrue(result.footRmsError < 0.002f, "foot RMS error too high: ${result.footRmsError}")
	}

	@Test
	fun `framesUsed counts only the frames selected after subsampling`() = runTest {
		val prior = auditDefaultLengths()
		val frame = auditPlantedFrame(auditIdentityPose(), prior)
		val frames = List(4) { frame }

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		val diagnostics = requireNotNull(result.diagnostics)
		assertEquals(4, diagnostics.framesTotal, "framesTotal")
		assertEquals(1, diagnostics.framesUsed, "framesUsed")
	}

	@Test
	fun `repeating the same frames does not change the fit or its uncertainty`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(
			prior,
			mapOf(SkeletonBone.UPPER_LEG to 1.05f, SkeletonBone.UPPER_CHEST to 0.94f, SkeletonBone.UPPER_WAIST to 1.06f),
		)
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false)
		val unique = recording.recording(300)
		// The recording rate is higher than the pose moves: each sampled pose is held for 5 frames.
		val repeated = unique.flatMap { frame -> List(5) { frame } }

		val uniqueResult = AutoBone.process(unique, currentLengths = prior, prior = prior)
		val repeatedResult = AutoBone.process(repeated, currentLengths = prior, prior = prior)

		val uniqueDiagnostics = requireNotNull(uniqueResult.diagnostics)
		val repeatedDiagnostics = requireNotNull(repeatedResult.diagnostics)
		for (bone in AutoBone.ADJUSTABLE_BONES) {
			assertEquals(
				uniqueResult.lengths.getValue(bone),
				repeatedResult.lengths.getValue(bone),
				0.0002f,
				"$bone length changed when frames were repeated",
			)
			val uniqueStd = uniqueDiagnostics.posteriorStd.getValue(bone)
			val repeatedStd = repeatedDiagnostics.posteriorStd.getValue(bone)
			assertEquals(
				uniqueStd,
				repeatedStd,
				maxOf(0.01f * uniqueStd, 0.0001f),
				"$bone posterior std changed when frames were repeated",
			)
		}
	}
}

class AutoBoneAuditTest {
	@Test
	fun `audit synthetic clean skeleton`() = runTest {
		val truth = auditTruth()
		val prior = auditDefaultLengths()
		val frames = auditPlantedRecording(truth, frameCount = 1500, seed = 7)
		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)
		auditReport("synthetic_clean", truth, prior, result)
	}

	@Test
	fun `audit synthetic sensor noise`() = runTest {
		val truth = auditTruth()
		val prior = auditDefaultLengths()
		val clean = auditPlantedRecording(truth, frameCount = 1500, seed = 7)
		val frames = auditAddNoise(clean, rotationSigmaRad = 0.5f * (PI / 180.0).toFloat(), positionSigma = 0.002f, seed = 21)
		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)
		auditReport("synthetic_noise", truth, prior, result)
	}

	@Test
	fun `audit synthetic false contacts`() = runTest {
		val truth = auditTruth()
		val prior = auditDefaultLengths()
		val clean = auditPlantedRecording(truth, frameCount = 1500, seed = 7)
		val falseContacts = auditFalseContactRecording(truth, frameCount = 250, seed = 33)
		val frames = (clean + falseContacts).shuffled(Random(41))
		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)
		auditReport("synthetic_false_contacts", truth, prior, result)
	}

	@Test
	fun `audit realistic partially measured torso`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(
			prior,
			mapOf(SkeletonBone.UPPER_LEG to 1.05f, SkeletonBone.UPPER_CHEST to 0.94f, SkeletonBone.UPPER_WAIST to 1.06f),
		)
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false)
		val frames = recording.recording(1500)
		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)
		auditReport("realistic_partial_torso", truth, prior, result)
	}

	@Test
	fun `audit realistic sitting bent torso`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(prior, mapOf(SkeletonBone.UPPER_LEG to 1.06f, SkeletonBone.UPPER_CHEST to 0.95f))
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false)
		val frames = recording.recording(1500) { f, lengths -> sittingPose(f, lengths) }
		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)
		auditReport("realistic_sitting", truth, prior, result)
	}

	@Test
	fun `audit realistic partially measured torso with sensor noise`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(
			prior,
			mapOf(SkeletonBone.UPPER_LEG to 1.05f, SkeletonBone.UPPER_CHEST to 0.94f, SkeletonBone.UPPER_WAIST to 1.06f),
		)
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false)
		val clean = recording.recording(1500)
		val frames = auditAddNoise(clean, rotationSigmaRad = 0.5f * (PI / 180.0).toFloat(), positionSigma = 0.002f, seed = 55)
		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)
		auditReport("realistic_partial_torso_noise", truth, prior, result)
	}

	@Test
	fun `audit correlated repeated poses`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(
			prior,
			mapOf(SkeletonBone.UPPER_LEG to 1.05f, SkeletonBone.UPPER_CHEST to 0.94f, SkeletonBone.UPPER_WAIST to 1.06f),
		)
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false)
		val unique = recording.recording(300)
		val repeated = unique.flatMap { frame -> List(5) { frame } }
		val uniqueResult = AutoBone.process(unique, currentLengths = prior, prior = prior)
		val repeatedResult = AutoBone.process(repeated, currentLengths = prior, prior = prior)
		auditReport("correlated_unique", truth, prior, uniqueResult)
		auditReport("correlated_repeated5x", truth, prior, repeatedResult)
	}

	@Test
	fun `audit realistic arm position trackers`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(
			prior,
			mapOf(
				SkeletonBone.SHOULDERS_DISTANCE to 1.10f,
				SkeletonBone.SHOULDERS_WIDTH to 0.92f,
				SkeletonBone.UPPER_ARM to 1.10f,
				SkeletonBone.LOWER_ARM to 0.90f,
			),
		)
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false, armTrackers = true)
		val frames = recording.recording(1500)
		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)
		auditReport("realistic_arms", truth, prior, result)
	}
}
