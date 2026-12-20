// FIELDS NESTED IN THE TARGET (Q24 2026-12-04 09:17:31): the model wrote the basket drop pose as
// {"target_cm": {"x": 2.07, "y": 9.4, "z": 19.53, "wrist_pitch_degrees": -4.13}, "gripper_after": 0.65}. The parser reads
// the wrist pitch from the motion_proposal itself, so the -4.13 was lost, the preferred pitch (-60) was asked for and the
// target snapped it to -42.6. A wrist or gripper field the model put inside its target object counts as the proposal's
// own, unless the proposal gives that field itself (the proposal's own wins).

// The objects a target may be given in (App.tsx parseAiMotionProposalFromObject, absoluteTarget).
const TargetKeys = ["target_cm", "target", "target_position_cm", "target_position", "coordinates_cm", "coordinates"] as const;
// The proposal's own fields a model has been seen to nest there (the wrist pitch by any of its names, the chained gripper).
const LiftedFields = ["wrist_pitch_degrees", "target_wrist_pitch_degrees", "wrist_pitch", "wrist_pitch_delta_degrees",
  "gripper_before", "gripper_after"] as const;

const IsRecord = (Value: unknown): Value is Record<string, unknown> =>
  !!Value && typeof Value === "object" && !Array.isArray(Value);

/**
 * The motion_proposal with any wrist or gripper field found inside its target object lifted to the proposal itself (a
 * copy; the same object when nothing was nested). Lifted: the names of the fields lifted, in order.
 */
export function LiftNestedMotionFields(Source: Record<string, unknown>): { Source: Record<string, unknown>; Lifted: string[] } {
  let Out = Source;
  const Lifted: string[] = [];
  for (const Key of TargetKeys) {
    const Target = Source[Key];
    if (!IsRecord(Target)) continue;
    for (const Field of LiftedFields) {
      if (Target[Field] === undefined || Out[Field] !== undefined) continue;
      if (Out === Source) Out = { ...Source };
      Out[Field] = Target[Field];
      Lifted.push(Field);
    }
  }
  return { Source: Out, Lifted };
}
