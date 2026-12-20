import { useRef, useState, type PointerEvent as ReactPointerEvent } from "react";
import { ReadDashboardSetting, SaveDashboardSetting } from "../lib/DashboardLayout";

// Free resizing for the dashboard's panels: a height (or width) the user dragged to,
// kept per mode in localStorage (SaveDashboardSetting wraps it in try/catch), or null
// for the panel's own fitted size. Only a small floor keeps a panel's edge grabbable.
export const MinimumPanelSize = 28;

function ReadSize(Key: string): number | null {
  const Value = ReadDashboardSetting(Key);
  return typeof Value === "number" && Number.isFinite(Value) && Value >= MinimumPanelSize ? Value : null;
}

export function UseSavedHeight(Key: string): [number | null, (Height: number, Save: boolean) => void, () => void] {
  const [Saved, SetSaved] = useState<{ Key: string; Value: number | null }>(() => ({ Key, Value: ReadSize(Key) }));
  // The key changes with the mode: read the other mode's size.
  const Value = Saved.Key === Key ? Saved.Value : ReadSize(Key);
  if (Saved.Key !== Key) SetSaved({ Key, Value });
  const Set = (Height: number, Save: boolean) => {
    const Next = Math.max(MinimumPanelSize, Math.round(Height));
    SetSaved({ Key, Value: Next });
    if (Save) SaveDashboardSetting(Key, Next);
  };
  const Reset = () => { SetSaved({ Key, Value: null }); SaveDashboardSetting(Key, null); };
  return [Value, Set, Reset];
}

type ResizeHandleProps = {
  Label: string;
  /** The element whose size the drag changes. */
  Target: () => HTMLElement | null;
  OnResize: (Size: number, Save: boolean) => void;
  OnReset: () => void;
  /** "Height" (a bottom edge, the default) or "Width" (a side edge; dragging left grows it when Invert is set). */
  Axis?: "Height" | "Width";
  Invert?: boolean;
  ClassName?: string;
};

export default function ResizeHandle({ Label, Target, OnResize, OnReset, Axis = "Height", Invert = false, ClassName = "" }: ResizeHandleProps) {
  const Drag = useRef<{ PointerId: number; From: number; Start: number; Scale: number; Last: number } | null>(null);
  const Vertical = Axis === "Height";
  const Measure = () => {
    const Element = Target();
    if (!Element) return null;
    const Rect = Element.getBoundingClientRect();
    const Css = Vertical ? Element.offsetHeight : Element.offsetWidth;
    // A column the dashboard has zoomed to fit: pointer pixels are not CSS pixels.
    const Scale = Css ? (Vertical ? Rect.height : Rect.width) / Css : 1;
    return { Css, Scale: Scale > 0 ? Scale : 1 };
  };
  const Start = (Event: ReactPointerEvent<HTMLDivElement>) => {
    if (Event.button !== 0) return;
    const Size = Measure();
    if (!Size) return;
    Event.preventDefault(); Event.stopPropagation();
    Event.currentTarget.setPointerCapture(Event.pointerId);
    Drag.current = { PointerId: Event.pointerId, From: Vertical ? Event.clientY : Event.clientX, Start: Size.Css, Scale: Size.Scale, Last: Size.Css };
    document.documentElement.dataset.panelResizing = Axis;
  };
  const Move = (Event: ReactPointerEvent<HTMLDivElement>) => {
    const Current = Drag.current;
    if (!Current || Current.PointerId !== Event.pointerId) return;
    const Delta = ((Vertical ? Event.clientY : Event.clientX) - Current.From) / Current.Scale * (Invert ? -1 : 1);
    Current.Last = Math.max(MinimumPanelSize, Current.Start + Delta);
    OnResize(Current.Last, false);
  };
  const Finish = (Event: ReactPointerEvent<HTMLDivElement>) => {
    const Current = Drag.current;
    if (!Current) return;
    Drag.current = null;
    delete document.documentElement.dataset.panelResizing;
    if (Event.currentTarget.hasPointerCapture(Current.PointerId)) Event.currentTarget.releasePointerCapture(Current.PointerId);
    OnResize(Current.Last, true);
  };
  return (
    <div className={`panel-resize-handle ${ClassName}`} data-axis={Axis} role="separator" tabIndex={0}
      aria-orientation={Vertical ? "horizontal" : "vertical"} aria-label={`Resize ${Label}`}
      title={`Drag to resize ${Label}. Arrow keys also work; double-click to reset.`}
      onPointerDown={Start} onPointerMove={Move} onPointerUp={Finish} onPointerCancel={Finish} onDoubleClick={OnReset}
      onKeyDown={Event => {
        const Step = Event.shiftKey ? 48 : 16;
        const Grow = Vertical ? Event.key === "ArrowDown" : Event.key === (Invert ? "ArrowLeft" : "ArrowRight");
        const Shrink = Vertical ? Event.key === "ArrowUp" : Event.key === (Invert ? "ArrowRight" : "ArrowLeft");
        if (!Grow && !Shrink) return;
        const Size = Measure();
        if (!Size) return;
        Event.preventDefault();
        OnResize(Size.Css + (Grow ? Step : -Step), true);
      }}><span /></div>
  );
}
