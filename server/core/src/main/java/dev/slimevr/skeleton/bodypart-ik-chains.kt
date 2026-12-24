package dev.slimevr.skeleton

import solarxr_protocol.datatypes.BodyPart

// TODO Should this be generated from the BodyPart structure using start and end points?
val BODY_PART_IK_CHAIN_MAP: BodyPartMap<IKChain> = BodyPartMap(
	mapOf(
		BodyPart.LEFT_LOWER_ARM to listOf(
			BodyPart.LEFT_UPPER_ARM,
			BodyPart.LEFT_LOWER_ARM,
		),
		BodyPart.RIGHT_LOWER_ARM to listOf(
			BodyPart.RIGHT_UPPER_ARM,
			BodyPart.RIGHT_LOWER_ARM,
		),
// 		BodyPart.LOWER_WAIST to listOf(
// 			BodyPart.UPPER_CHEST,
// 			BodyPart.LOWER_CHEST,
// 			BodyPart.UPPER_WAIST,
// 			BodyPart.LOWER_WAIST,
// 		),
		BodyPart.LEFT_LOWER_LEG to listOf(
			BodyPart.LEFT_UPPER_LEG,
			BodyPart.LEFT_LOWER_LEG,
		),
		BodyPart.RIGHT_LOWER_LEG to listOf(
			BodyPart.RIGHT_UPPER_LEG,
			BodyPart.RIGHT_LOWER_LEG,
		),
	),
)

private val SINGLE_PART_IK_CHAINS: BodyPartMap<IKChain> = BodyPartMap(
	BodyPart.entries.associateWith { listOf(it) },
)

/** Returns the IK chain whose end bone is [bodyPart], or a single-bone chain when it has none. */
fun ikChainFor(bodyPart: BodyPart): IKChain = BODY_PART_IK_CHAIN_MAP[bodyPart] ?: SINGLE_PART_IK_CHAINS.getValue(bodyPart)
