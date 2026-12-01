// What the skill policy (SmolVLA, or π0.5: Policy names it) was last sent, in the AI Control card's skill run card: the camera
// frame with the target drawn in (its 3D box and a crosshair, back end/SkillTargetView.py; the bridge's GET /skills/view.jpg)
// and the exact words that went with it, so a miss can be told from a wrong target at a glance. The frame is fetched (not an
// <img src>) so a page on another device sends its password (lib/RemoteAccess.ts InstallPasswordFetch). Click it for full size.
import { useEffect, useRef, useState } from "react";
import type { SkillView as SkillViewState } from "../lib/Skills";

export default function SkillView({ View, Url, Policy = "SmolVLA" }: { View: SkillViewState; Url: string; Policy?: string }) {
  const [Source, SetSource] = useState<string | null>(null);
  const Shown = useRef<string | null>(null);
  useEffect(() => () => { if (Shown.current) URL.revokeObjectURL(Shown.current); Shown.current = null; }, []);
  useEffect(() => {
    const Abort = new AbortController();
    void (async () => {
      try {
        const Response = await fetch(`${Url}?seq=${View.Seq}`, { cache: "no-store", signal: Abort.signal });
        if (!Response.ok || Response.status === 204) return;
        const Image = await Response.blob();
        if (Abort.signal.aborted || !Image.type.startsWith("image/")) return;
        const Next = URL.createObjectURL(Image);
        if (Shown.current) URL.revokeObjectURL(Shown.current);
        Shown.current = Next;
        SetSource(Next);
      } catch { /* No frame: the words below still say what was sent. */ }
    })();
    return () => Abort.abort();
  }, [Url, View.Seq, View.Time]);
  const Raw = View.Annotated ? "" : ` (raw frame${View.Why ? `: ${View.Why}` : ""})`;
  return <div className="skills-view" data-annotated={View.Annotated ? "yes" : "no"} data-seq={View.Seq}>
    {Source && <a href={Source} target="_blank" rel="noreferrer" title={`The frame ${Policy} was sent. Click for full size.`}>
      <img src={Source} alt={View.Annotated ? `The camera frame ${Policy} was sent, the target outlined` : `The camera frame ${Policy} was sent`} /></a>}
    <small title={`${View.Task}${Raw}`}><b>Sent to {Policy}</b> {View.Task}{Raw}</small>
  </div>;
}
