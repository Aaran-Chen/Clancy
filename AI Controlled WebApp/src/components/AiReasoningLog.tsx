import { useLayoutEffect, useRef, useState } from "react";
import { UseAiReasoning } from "../lib/AiReasoning";
import ResizeHandle, { UseSavedHeight } from "./ResizeHandle";

// The AI's reasoning for the current task (lib/AiReasoning.ts), step by step, newest at
// the bottom. It follows new steps unless you have scrolled up to read earlier ones; a
// button brings you back to the newest. Drag its bottom edge to make it taller or shorter.
export default function AiReasoningLog({ Mode }: { Mode: string }) {
  const Entries = UseAiReasoning();
  const ListRef = useRef<HTMLDivElement>(null);
  const PinnedRef = useRef(true);
  const LastTopRef = useRef(0);
  const [Pinned, SetPinned] = useState(true);
  const [Height, SetHeight, ResetHeight] = UseSavedHeight(`${Mode}.AiReasoning.Height`);
  useLayoutEffect(() => {
    const Element = ListRef.current;
    if (Element && PinnedRef.current) { Element.scrollTop = Element.scrollHeight; LastTopRef.current = Element.scrollTop; }
  }, [Entries, Height]);
  // The panel resized (a drag, the window, the column fitting): stay on the newest if following it.
  useLayoutEffect(() => {
    const Element = ListRef.current;
    if (!Element) return;
    const Observer = new ResizeObserver(() => {
      if (PinnedRef.current) { Element.scrollTop = Element.scrollHeight; LastTopRef.current = Element.scrollTop; }
    });
    Observer.observe(Element);
    return () => Observer.disconnect();
  }, []);
  const OnScroll = () => {
    const Element = ListRef.current;
    if (!Element) return;
    const AtBottom = Element.scrollHeight - Element.scrollTop - Element.clientHeight < 24;
    // Only scrolling up stops the follow (a resize can move the bottom away by itself); reaching the bottom resumes it.
    const Up = Element.scrollTop < LastTopRef.current - 1;
    LastTopRef.current = Element.scrollTop;
    const Next = AtBottom ? true : Up ? false : PinnedRef.current;
    if (Next !== PinnedRef.current) { PinnedRef.current = Next; SetPinned(Next); }
  };
  const Latest = () => {
    const Element = ListRef.current;
    PinnedRef.current = true; SetPinned(true);
    if (Element) Element.scrollTop = Element.scrollHeight;
  };
  let LastTask: string | null = null;
  return (
    <div className="ai-reasoning" data-user-height={Height !== null || undefined} style={Height !== null ? { height: Height, flex: "none" } : undefined}>
      <div className="ai-reasoning-head">
        <span className="ai-reply-label">Reasoning</span>
        <small>{Entries.length ? `${Entries.length} step${Entries.length === 1 ? "" : "s"}` : ""}</small>
        {!Pinned && Entries.length ? <button type="button" onClick={Latest} data-tip="Scrolls to the newest reasoning and follows it again.">Latest</button> : null}
      </div>
      <div className="ai-reasoning-list" ref={ListRef} onScroll={OnScroll} role="log" aria-live="polite" aria-label="AI reasoning">
        {Entries.length ? Entries.map(Entry => {
          const NewTask = Entry.Task && Entry.Task !== LastTask;
          if (Entry.Task) LastTask = Entry.Task;
          return (
            <div key={Entry.Id} className="ai-reasoning-entry">
              {NewTask ? <div className="ai-reasoning-task">Task: {Entry.Task}</div> : null}
              <span className="ai-reasoning-meta">{new Date(Entry.Time).toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", second: "2-digit" })}
                {" · "}{Entry.Source}{Entry.Step !== null ? ` · step ${Entry.Step}` : ""}</span>
              <span className="ai-reasoning-text">{Entry.Text}</span>
            </div>
          );
        }) : <div className="ai-reasoning-empty">The AI's reasoning shows here as each step arrives.</div>}
      </div>
      <ResizeHandle Label="AI reasoning" Target={() => ListRef.current?.parentElement ?? null} OnResize={SetHeight} OnReset={ResetHeight} />
    </div>
  );
}
