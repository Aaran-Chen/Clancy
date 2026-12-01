// The running skill's two phases in the AI Control card's skill run card (lib/Skills.ts, back end/SkillRunner.py): "Reaching
// (IK)", the bridge's own checked move to a pre-pose near the target (split reach, back end/SkillReach.py), then "Policy",
// the skill policy's chunks. Under them, the pre-pose (where, the wrist, planned only in a dry run, reached, or refused
// and why) and, once the skill has ended, its times, so the real arm's planning, reach, settle and chunk times can be
// read at a glance (each line's whole text is its title). Nothing of it on a bridge from before split reach.
import { SkillPhaseDetail, SkillPhaseLabels, SkillPhaseMarks, type SkillsState } from "../lib/Skills";

export default function SkillPhases({ Skills }: { Skills: SkillsState }) {
  if (Skills.SplitReach === null) return null;
  const Marks = SkillPhaseMarks(Skills), Detail = SkillPhaseDetail(Skills);
  return <div className="skills-phases" role="group" aria-label="Skill phases" data-phase={Skills.Phase || "none"}
    data-split-reach={Skills.SplitReach ? "on" : "off"}>
    <span className="skills-phase" data-phase-name="reach" data-state={Marks.Reach}
      title="The arm's own IK and checked move to the pre-pose (split reach)">{SkillPhaseLabels.reach}</span>
    <i aria-hidden="true">›</i>
    <span className="skills-phase" data-phase-name="policy" data-state={Marks.Policy}
      title="The skill policy's chunks, each gated and sent as the arm's own checked move">{SkillPhaseLabels.policy}</span>
    {Detail.Reach && <small data-phase-detail="reach" title={Detail.Reach}>{Detail.Reach}</small>}
    {Detail.Times && <small data-phase-detail="times" title={Detail.Times}>{Detail.Times}</small>}
  </div>;
}
