package dev.slimevr.solarxr

import dev.slimevr.TestAppContext
import dev.slimevr.autobone.AutoBone
import dev.slimevr.autobone.AutoBoneFrame
import dev.slimevr.autobone.RecordedBone
import dev.slimevr.buildTestErrorReporting
import dev.slimevr.buildTestSkeleton
import dev.slimevr.config.AppConfig
import dev.slimevr.config.MemoryStorage
import dev.slimevr.context.Context
import dev.slimevr.skeleton.BoneInput
import dev.slimevr.skeleton.DEFAULT_SKELETON_STATE
import dev.slimevr.skeleton.InputSkeleton
import dev.slimevr.skeleton.bodyPartMap
import dev.slimevr.skeleton.computeDefaultProportionsByBone
import dev.slimevr.solarxr.rpc.AutoBoneBehaviour
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.flow.launchIn
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import solarxr_protocol.MessageBundle
import solarxr_protocol.datatypes.BodyPart
import solarxr_protocol.rpc.AutoBoneApplyRequest
import solarxr_protocol.rpc.AutoBoneEpochResponse
import solarxr_protocol.rpc.AutoBoneProcessRequest
import solarxr_protocol.rpc.AutoBoneProcessStatusResponse
import solarxr_protocol.rpc.AutoBoneProcessType
import solarxr_protocol.rpc.RpcMessage
import solarxr_protocol.rpc.SkeletonBone
import kotlin.math.min
import kotlin.random.Random
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

private const val HEIGHT = 1.6f

private val SPINE = listOf(
	BodyPart.NECK,
	BodyPart.UPPER_CHEST,
	BodyPart.LOWER_CHEST,
	BodyPart.UPPER_WAIST,
	BodyPart.LOWER_WAIST,
)

private val CHAIN = listOf(
	BodyPart.HEAD,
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

private fun defaultLengths(): Map<SkeletonBone, Float> = computeDefaultProportionsByBone(HEIGHT).mapKeys { SkeletonBone.valueOf(it.key) }

private fun truth(): Map<SkeletonBone, Float> {
	val base = defaultLengths().toMutableMap()
	base[SkeletonBone.UPPER_LEG] = base.getValue(SkeletonBone.UPPER_LEG) * 1.05f
	base[SkeletonBone.LOWER_LEG] = base.getValue(SkeletonBone.LOWER_LEG) * 0.97f
	base[SkeletonBone.UPPER_CHEST] = base.getValue(SkeletonBone.UPPER_CHEST) * 0.95f
	base[SkeletonBone.LOWER_WAIST] = base.getValue(SkeletonBone.LOWER_WAIST) * 1.08f
	return base
}

private fun localRotation(rng: Random, amplitude: Float): Quaternion = Quaternion.rotationAroundXAxis((rng.nextFloat() * 2f - 1f) * amplitude) *
	Quaternion.rotationAroundYAxis((rng.nextFloat() * 2f - 1f) * amplitude * 0.5f) *
	Quaternion.rotationAroundZAxis((rng.nextFloat() * 2f - 1f) * amplitude * 0.5f)

/** A symmetric pose (both feet at the same height) with random spine and leg rotations. */
private fun symmetricPose(rng: Random, amplitude: Float): Map<BodyPart, Quaternion> {
	val world = HashMap<BodyPart, Quaternion>()
	world[BodyPart.HEAD] = Quaternion.IDENTITY
	var parent = Quaternion.IDENTITY
	for (part in SPINE) {
		parent *= localRotation(rng, amplitude)
		world[part] = parent
	}
	world[BodyPart.HIP] = Quaternion.IDENTITY
	val upper = localRotation(rng, amplitude)
	world[BodyPart.LEFT_UPPER_LEG] = upper
	world[BodyPart.RIGHT_UPPER_LEG] = upper
	val lower = upper * localRotation(rng, amplitude)
	world[BodyPart.LEFT_LOWER_LEG] = lower
	world[BodyPart.RIGHT_LOWER_LEG] = lower
	return world
}

private fun buildFrame(world: Map<BodyPart, Quaternion>, headPosition: Vector3): AutoBoneFrame {
	val bones = bodyPartMap<RecordedBone>()
	for (part in CHAIN) {
		bones[part] = RecordedBone(
			rotation = world[part] ?: Quaternion.IDENTITY,
			acceleration = Vector3.ZERO,
			position = if (part == BodyPart.HEAD) headPosition else null,
			isRotationActive = true,
			isAccelerationActive = false,
			isPositionActive = part == BodyPart.HEAD,
		)
	}
	return AutoBoneFrame(floorLevel = 0f, skeletonHeight = HEIGHT, bones = bones)
}

private fun plantedFrame(world: Map<BodyPart, Quaternion>, lengths: Map<SkeletonBone, Float>): AutoBoneFrame {
	val probe = buildFrame(world, Vector3.ZERO)
	val skeleton = AutoBone.chainSkeleton(probe, lengths)
	val leftY = skeleton.getValue(BodyPart.LEFT_LOWER_LEG).tailPosition.y
	val rightY = skeleton.getValue(BodyPart.RIGHT_LOWER_LEG).tailPosition.y
	return buildFrame(world, Vector3(0f, -min(leftY, rightY), 0f))
}

private fun syntheticFrames(lengths: Map<SkeletonBone, Float>, count: Int): List<AutoBoneFrame> {
	val rng = Random(17)
	return (0 until count).map { index ->
		val world = if (index % 5 == 0) CHAIN.associateWith { Quaternion.IDENTITY } else symmetricPose(rng, 1.0f)
		plantedFrame(world, lengths)
	}
}

private fun AutoBoneFrame.toInputs(): InputSkeleton {
	val inputs: InputSkeleton = bodyPartMap()
	for (part in CHAIN) {
		val bone = bones[part] ?: continue
		inputs[part] = BoneInput(
			bodyPart = part,
			headOffset = Vector3.ZERO,
			offset = Vector3.ZERO,
			poseTime = null,
			rotation = bone.rotation,
			acceleration = bone.acceleration,
			position = bone.position,
			isRotationActive = bone.isRotationActive,
			isAccelerationActive = bone.isAccelerationActive,
			isPositionActive = bone.isPositionActive,
		)
	}
	return inputs
}

@OptIn(ExperimentalCoroutinesApi::class)
private suspend fun awaitUntil(scope: TestScope, condition: () -> Boolean) {
	val deadline = System.nanoTime() + 5_000_000_000L
	while (!condition() && System.nanoTime() < deadline) {
		scope.runCurrent()
		Thread.sleep(5)
	}
	scope.runCurrent()
}

@OptIn(ExperimentalCoroutinesApi::class)
class AutoBoneBehaviourTest {
	@Test
	fun `records, processes and applies proportions over RPC`() = runTest {
		val config = AppConfig.create(backgroundScope, MemoryStorage())
		val skeleton = buildTestSkeleton(backgroundScope, config.userConfig)
		val errorReporting = buildTestErrorReporting(backgroundScope, config.globalConfig)
		val sent = mutableListOf<RpcMessage>()

		val context = Context.create(
			initialState = SolarXRBridgeState(dataFeedConfigs = listOf()),
			scope = backgroundScope,
			reducer = ::reduce,
			behaviours = listOf(AutoBoneBehaviour(skeleton, config.userConfig, errorReporting)),
			name = "AutoBoneTest",
		)
		val bridge = SolarXRBridge(id = 1, context = context, appContext = object : TestAppContext() {})
		bridge.outbound.on<MessageBundle> { bundle ->
			bundle.rpcMsgs.orEmpty().mapNotNull { it.message }.forEach(sent::add)
		}.launchIn(backgroundScope)
		bridge.startObserving()
		runCurrent()

		// Record synthetic planted frames through the recorder.
		val before = config.userConfig.context.state.value.data
		val frames = syntheticFrames(truth(), 200)
		bridge.rpcDispatcher.emit(AutoBoneProcessRequest(AutoBoneProcessType.RECORD))
		runCurrent()
		assertTrue(skeleton.autoBone.isRecording)
		frames.forEachIndexed { i, frame ->
			skeleton.autoBone.sample(
				DEFAULT_SKELETON_STATE.copy(floorLevel = frame.floorLevel),
				frame.toInputs(),
				nowNanos = i * 20_000_000L,
			)
		}
		skeleton.autoBone.stopRecording()
		runCurrent()
		val recordDone = sent.filterIsInstance<AutoBoneProcessStatusResponse>().last()
		assertEquals(AutoBoneProcessType.RECORD, recordDone.processType)
		assertTrue(recordDone.completed && recordDone.success)

		// Process the recording.
		bridge.rpcDispatcher.emit(AutoBoneProcessRequest(AutoBoneProcessType.PROCESS))
		awaitUntil(this) { sent.any { it is AutoBoneProcessStatusResponse && it.processType == AutoBoneProcessType.PROCESS && it.completed } }
		val processDone = sent.filterIsInstance<AutoBoneProcessStatusResponse>().last { it.processType == AutoBoneProcessType.PROCESS }
		assertTrue(processDone.success)
		val epochs = sent.filterIsInstance<AutoBoneEpochResponse>()
		assertTrue(epochs.isNotEmpty())
		val lastParts = epochs.last().adjustedSkeletonParts.orEmpty().associateBy { it.bone }
		assertEquals(AutoBone.ADJUSTABLE_BONES.size, lastParts.size)

		// Apply the result to the user config.
		bridge.rpcDispatcher.emit(AutoBoneApplyRequest())
		runCurrent()
		val user = config.userConfig.context.state.value.data
		val heightBones = listOf(
			SkeletonBone.NECK,
			SkeletonBone.UPPER_CHEST,
			SkeletonBone.LOWER_CHEST,
			SkeletonBone.UPPER_WAIST,
			SkeletonBone.LOWER_WAIST,
			SkeletonBone.HIP,
			SkeletonBone.UPPER_LEG,
			SkeletonBone.LOWER_LEG,
		)
		// The height bones are applied together, as fitted
		for (bone in heightBones) {
			assertEquals(lastParts.getValue(bone).value, user.proportions.getValue(bone.name), 1e-4f, bone.name)
		}
		// The recording has no arm tracker: the arms keep what the user had
		assertEquals(before.proportions[SkeletonBone.UPPER_ARM.name], user.proportions[SkeletonBone.UPPER_ARM.name])
		// The height comes from the headset calibration, AutoBone does not rewrite it
		assertEquals(before.userHeight, user.userHeight)
	}
}
