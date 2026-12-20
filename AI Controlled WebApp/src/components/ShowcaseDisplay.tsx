import { useEffect, useLayoutEffect, useMemo, useRef, useState, type PointerEvent as ReactPointerEvent } from "react";
import type { AiReasoningEntry } from "../lib/AiReasoning";
import ArmCanvas from "./ArmCanvas";
import { SetCadAlignment, GetCadAlignment, type CadAlignment } from "../lib/CadKinematics";
import {
  DISPLAY_HOME_OFFSET_CM, HOME_RAW, INITIAL_SERVOS, RefreshCadFrame, SERVO_ORDER, applyDisplayHomeOffsetToJoints,
  currentAngles, forwardDisplayKinematics, type Point3, type ServoName, type ServoState, type TargetPose,
} from "../lib/robotModel";
import { ReadViewSettings } from "../lib/ViewSettings";
import { ShowcaseChannelName, type ShowcaseCad, type ShowcaseEvent, type ShowcaseKind, type ShowcaseMessage, type ShowcaseSay } from "../lib/Showcase";
import "./ShowcaseDisplay.css";

// The demo booth's read-only windows (?display=reasoning|camera|cad, lib/Showcase.ts). They listen to the control
// tab's BroadcastChannel and read the bridge (a websocket that is only read, and the camera frame); they never send
// a command, connect an arm or start a task.
const BridgeHost = window.location.hostname || "127.0.0.1";
const WsUrl = `ws://${BridgeHost}:8000/ws`;
const FrameUrl = `http://${BridgeHost}:8000/depthcam/frame.jpg`;
const OverlayUrl = `http://${BridgeHost}:8000/depthcam/overlay.png`;
const DepthAtUrl = `http://${BridgeHost}:8000/depthcam/depth-at`;

/** The control tab's channel: a hello now and every 2 s (the host answers the first with everything it has). */
function UseShowcaseChannel(OnMessage: (Message: ShowcaseMessage) => void) {
  const Latest = useRef(OnMessage); Latest.current = OnMessage;
  useEffect(() => {
    if (typeof BroadcastChannel === "undefined") return;
    const Channel = new BroadcastChannel(ShowcaseChannelName);
    Channel.onmessage = (Event: MessageEvent<ShowcaseMessage>) => { if (Event.data) Latest.current(Event.data); };
    const Hello = () => Channel.postMessage({ Kind: "hello" } satisfies ShowcaseMessage);
    Hello();
    const Timer = window.setInterval(Hello, 2000);
    return () => { window.clearInterval(Timer); Channel.close(); };
  }, []);
}

/** The bridge's state messages, read only: this socket never sends anything. Reconnects after a drop. */
function UseBridgeState(OnState: (Message: any) => void) {
  const Latest = useRef(OnState); Latest.current = OnState;
  useEffect(() => {
    let Socket: WebSocket | null = null, Timer = 0, Closed = false;
    const Open = () => {
      if (Closed) return;
      Socket = new WebSocket(WsUrl);
      Socket.onmessage = Event => {
        try { const Message = JSON.parse(Event.data); if (Message?.type === "state") Latest.current(Message); } catch { /* Not JSON. */ }
      };
      Socket.onclose = () => { if (!Closed) Timer = window.setTimeout(Open, 2000); };
    };
    Open();
    return () => { Closed = true; window.clearTimeout(Timer); Socket?.close(); };
  }, []);
}

function ApplyFrame(Alignment: CadAlignment | null | undefined, HomeRaw: Partial<Record<ServoName, number>> | null | undefined, Offset: Point3 | null | undefined) {
  let Changed = false;
  if (Alignment && Alignment.Version !== GetCadAlignment().Version && SetCadAlignment(Alignment)) { RefreshCadFrame(); Changed = true; }
  if (Offset && ["x", "y", "z"].every(Axis => Number.isFinite((Offset as any)[Axis]))) Object.assign(DISPLAY_HOME_OFFSET_CM, Offset);
  if (HomeRaw) for (const Name of SERVO_ORDER) if (Number.isFinite(HomeRaw[Name])) HOME_RAW[Name] = HomeRaw[Name] as number;
  return Changed;
}

const Visual = (Point: Point3): Point3 => ({ ...Point, x: -Point.x });
const NoTarget: TargetPose = { x: 0, y: 0, z: 0, wristPitch: 0 } as TargetPose;
const Noop = () => {};

function CadView() {
  // The control tab's pose (exactly what its CAD view draws) wins; the bridge's own state stands in while no control
  // tab has posted for 3 s.
  const [Cad, SetCad] = useState<ShowcaseCad | null>(null);
  const [Bridge, SetBridge] = useState<{ Servos: Record<ServoName, ServoState>; Joints: Point3[] | null; Time: number } | null>(null);
  const [, SetRevision] = useState(0);
  UseShowcaseChannel(Message => {
    const Next = Message.Kind === "cad" ? Message.Cad : Message.Kind === "snapshot" ? Message.Cad : null;
    if (!Next) return;
    if (ApplyFrame(Next.Alignment, Next.HomeRaw, Next.WorkspaceOffset)) SetRevision(R => R + 1);
    SetCad({ ...Next, Time: Date.now() });
  });
  UseBridgeState(Message => {
    if (ApplyFrame(message_alignment(Message), Message.home_raw, Message.workspace_offset)) SetRevision(R => R + 1);
    SetBridge(Previous => {
      const Servos = { ...(Previous?.Servos ?? INITIAL_SERVOS) };
      for (const Name of SERVO_ORDER) {
        const Incoming = Message.servos?.[Name];
        if (!Incoming) continue;
        Servos[Name] = { ...Servos[Name], presentRaw: Incoming.present_raw ?? Servos[Name].presentRaw, targetRaw: Incoming.target_raw ?? Servos[Name].targetRaw,
          min: Incoming.range_min ?? Servos[Name].min, max: Incoming.range_max ?? Servos[Name].max, arcInverted: Incoming.arc_inverted ?? Servos[Name].arcInverted };
      }
      const Raw = Array.isArray(Message.joint_positions) ? Message.joint_positions as Point3[] : null;
      const Joints = Raw && Raw.every(P => [P?.x, P?.y, P?.z].every(Number.isFinite)) ? applyDisplayHomeOffsetToJoints(Raw) : null;
      return { Servos, Joints, Time: Date.now() };
    });
  });
  const [Now, SetNow] = useState(Date.now());
  useEffect(() => { const Timer = window.setInterval(() => SetNow(Date.now()), 1000); return () => window.clearInterval(Timer); }, []);
  const Hosted = Cad && Now - Cad.Time < 3000 ? Cad : null;
  const Fallback = useMemo(() => {
    const Servos = Bridge?.Servos ?? INITIAL_SERVOS;
    const Angles = currentAngles(Servos);
    return { Servos, Angles, Joints: (Bridge?.Joints ?? forwardDisplayKinematics(Angles)).map(Visual) };
  }, [Bridge]);
  const Settings = useMemo(() => ({ ...ReadViewSettings(), ShowViewCube: false, ShowBottomText: false, ShowHints: false, ShowJointMarkers: false }), []);
  const Angles = Hosted?.Angles ?? Fallback.Angles, Joints = Hosted?.Joints ?? Fallback.Joints;
  const Proposal = Hosted?.ProposalTarget ?? null;
  return (
    <div className="showcase showcase-cad" data-source={Hosted ? "control-tab" : Bridge ? "bridge" : "none"}>
      <ArmCanvas Settings={Settings} Mode={Hosted?.Mode ?? "Ai"} SelectedJoint={null} SelectedAxis={null}
        Servos={Hosted?.Servos ?? Fallback.Servos} OnSelectJoint={Noop}
        angles={Angles} previewAngles={Angles} joints={Joints} previewJoints={Joints} previewReachable
        proposalTarget={Proposal} targetWristPitchReachable effectiveWristPitch={Proposal?.wristPitch ?? 0}
        pitchGuide={[]} target={Proposal ?? NoTarget} TargetVisible={!!Proposal} TargetReadOnly
        targetEstimate={Hosted?.TargetEstimate ?? null} objectBox={Hosted?.ObjectBox ?? null}
        targetEditing={false} targetSnapping={false}
        onTargetDragStart={Noop} onTargetDragEnd={Noop} onTargetChange={Noop} />
    </div>
  );
}

function message_alignment(Message: any): CadAlignment | null {
  return Message?.cad_alignment && typeof Message.cad_alignment === "object" ? Message.cad_alignment as CadAlignment : null;
}

/** What the control tab has said: its reasoning list, Clancy Quick's narration, session events, whether its camera
 * image is mirrored (Facing view). A display tab opened later gets the history in the first snapshot. */
function UseShowcaseFeed() {
  const [Entries, SetEntries] = useState<AiReasoningEntry[]>([]);
  const [Says, SetSays] = useState<ShowcaseSay[]>([]);
  const [Events, SetEvents] = useState<ShowcaseEvent[]>([]);
  const [Mirrored, SetMirrored] = useState(false);
  const [HostSeen, SetHostSeen] = useState(false);
  UseShowcaseChannel(Message => {
    SetHostSeen(true);
    if (Message.Kind === "snapshot") {
      SetEntries(Message.Entries); SetSays(Message.Says); SetEvents(Message.Events);
      if (Message.Cad) SetMirrored(Message.Cad.CameraMirrored);
    } else if (Message.Kind === "reasoning") SetEntries(Message.Entries);
    else if (Message.Kind === "say") SetSays(Previous => [...Previous, Message.Say].slice(-80));
    else if (Message.Kind === "event") SetEvents(Previous => [...Previous, Message.Event].slice(-80));
    else if (Message.Kind === "cad") SetMirrored(Message.Cad.CameraMirrored);
  });
  return { Entries, Says, Events, Mirrored, HostSeen };
}

const Clock = (Time: number) => new Date(Time).toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", second: "2-digit" });
const Str = (Value: unknown) => typeof Value === "string" ? Value : null;

function CurrentTask(Entries: AiReasoningEntry[], Events: ShowcaseEvent[]): string | null {
  const Event = [...Events].reverse().find(E => E.Type === "ai_framework" && Str(E.Details.task));
  const Entry = [...Entries].reverse().find(E => E.Task);
  if (Event && (!Entry || Event.Time >= Entry.Time)) return Str(Event.Details.task);
  return Entry?.Task ?? null;
}

type FeedItem = { Key: string; Time: number; Kind: "reasoning" | "say"; Head: string; Text: string };

function ReasoningView() {
  const { Entries, Says, Events, HostSeen } = UseShowcaseFeed();
  const Task = CurrentTask(Entries, Events);
  const Feed = useMemo(() => {
    const Items: FeedItem[] = Entries.map(E => ({ Key: `r${E.Id}`, Time: E.Time, Kind: "reasoning" as const,
      Head: `${E.Source}${E.Step !== null ? ` · step ${E.Step}` : ""}`, Text: E.Text }));
    // Narration lines that only repeat a reasoning step (Quick's look and route lines carry it) are left out.
    for (const Say of Says) {
      // (Compared without the reasoning's own "Item 1, cup:" / "Item 1 route 2:" prefix, which the narration words differently.)
      if (Entries.some(E => { const Core = E.Text.replace(/^[^:]{0,80}:\s*/, ""); return Math.abs(E.Time - Say.Time) < 5000 && Core.length >= 12 && Say.Text.includes(Core); })) continue;
      Items.push({ Key: `s${Say.Id}`, Time: Say.Time, Kind: "say", Head: "", Text: Say.Text });
    }
    return Items.sort((A, B) => A.Time - B.Time).slice(-60);
  }, [Entries, Says]);
  const ListRef = useRef<HTMLDivElement>(null);
  useLayoutEffect(() => { const L = ListRef.current; if (L) L.scrollTop = L.scrollHeight; }, [Feed]);
  return (
    <div className="showcase showcase-reasoning">
      <header className="showcase-head">
        <span className="showcase-kicker">Qwen · live reasoning</span>
        <div className="showcase-task">{Task ? `“${Task}”` : HostSeen ? "Waiting for a task" : "Waiting for the control tab"}</div>
      </header>
      <div className="showcase-feed" ref={ListRef}>
        {Feed.length ? Feed.map(Item => (
          <div key={Item.Key} className={`showcase-item ${Item.Kind === "reasoning" ? "showcase-step" : "showcase-say"}`}>
            <span className="showcase-meta">{Clock(Item.Time)}{Item.Head ? ` · ${Item.Head}` : ""}</span>
            <span className="showcase-text">{Item.Text}</span>
          </div>
        )) : <div className="showcase-empty">Clancy's thinking shows here as each step arrives.</div>}
      </div>
    </div>
  );
}

type Look = { Item: number | null; Label: string; Point: [number, number]; Trash: boolean | null; Dest: { Label: string; Point: [number, number] } | null; Time: number };

/** Qwen's latest pick (the look reply's 0-1000 grid point in the image it saw) and what was measured there. */
function LatestLook(Events: ShowcaseEvent[]): { Look: Look | null; Measured: string | null } {
  let Look: Look | null = null, Measured: string | null = null;
  for (const E of Events) {
    if (E.Type === "ai_framework") { Look = null; Measured = null; continue; }
    if (E.Type !== "clancy_quick") continue;
    const D = E.Details as any;
    if (D.stage === "look") {
      const R = D.reply;
      if (R?.Done) { Look = null; Measured = null; continue; }
      if (Array.isArray(R?.Point) && R.Point.length === 2) {
        Look = { Item: typeof D.item === "number" ? D.item : null, Label: String(R.Label ?? "item"), Point: [Number(R.Point[0]), Number(R.Point[1])],
          Trash: typeof R.Trash === "boolean" ? R.Trash : null, Time: E.Time,
          Dest: R.Dest && Array.isArray(R.Dest.Point) ? { Label: String(R.Dest.Label ?? "spot"), Point: [Number(R.Dest.Point[0]), Number(R.Dest.Point[1])] } : null };
        Measured = null;
      }
    } else if (D.stage === "measure" && D.reply) {
      const S = D.reply.size_cm;
      Measured = D.reply.ok
        ? `measured${S ? ` ${Number(S.width).toFixed(1)} × ${Number(S.length).toFixed(1)} × ${Number(S.height).toFixed(1)} cm` : ""}${D.reply.in_basket ? " · already in the basket" : ""}`
        : "measure refused · pointing again";
    }
  }
  return { Look, Measured };
}

function CameraView() {
  const { Events, Mirrored } = UseShowcaseFeed();
  const [Src, SetSrc] = useState<string | null>(null);
  const [Aspect, SetAspect] = useState(16 / 9);
  const [Note, SetNote] = useState<string | null>("Connecting to the camera");
  useEffect(() => {
    let Cancelled = false, Url: string | null = null;
    const Abort = new AbortController();
    const Run = async () => {
      let Seq = 0;
      while (!Cancelled) {
        const Started = performance.now();
        try {
          const Response = await fetch(`${FrameUrl}?after=${Seq}`, { cache: "no-store", signal: Abort.signal });
          if (Response.status === 204) { await new Promise(R => window.setTimeout(R, 100)); continue; }
          if (!Response.ok) throw new Error(`HTTP ${Response.status}`);
          const Next = Number(Response.headers.get("X-Frame-Seq"));
          const Blob = await Response.blob();
          if (Cancelled) return;
          const Fresh = URL.createObjectURL(Blob);
          SetSrc(Fresh);
          if (Url) { const Old = Url; window.setTimeout(() => URL.revokeObjectURL(Old), 500); }
          Url = Fresh;
          Seq = Number.isFinite(Next) ? Next : Seq + 1;
          SetNote(null);
        } catch {
          if (Cancelled) return;
          Seq = 0;
          SetNote("Camera unavailable · retrying");
          await new Promise(R => window.setTimeout(R, 1000));
        }
        // About 10 frames a second.
        const Wait = 100 - (performance.now() - Started);
        if (Wait > 0) await new Promise(R => window.setTimeout(R, Wait));
      }
    };
    void Run();
    return () => { Cancelled = true; Abort.abort(); if (Url) URL.revokeObjectURL(Url); };
  }, []);
  // The depth overlay (blue near, red far), the bridge's /depthcam/overlay.png, about 10 a second (Aaran 2026-12-13).
  const [Overlay, SetOverlay] = useState<string | null>(null);
  useEffect(() => {
    let Cancelled = false, Url: string | null = null, Seq = 0;
    const Abort = new AbortController();
    const Run = async () => {
      while (!Cancelled) {
        const Started = performance.now();
        try {
          const Response = await fetch(`${OverlayUrl}?after=${Seq}`, { cache: "no-store", signal: Abort.signal });
          if (Response.status === 204) { await new Promise(R => window.setTimeout(R, 100)); continue; }
          if (!Response.ok) throw new Error(`HTTP ${Response.status}`);
          const Next = Number(Response.headers.get("X-Frame-Seq"));
          const Blob = await Response.blob();
          if (Cancelled) return;
          const Fresh = URL.createObjectURL(Blob);
          SetOverlay(Fresh);
          if (Url) { const Old = Url; window.setTimeout(() => URL.revokeObjectURL(Old), 500); }
          Url = Fresh;
          Seq = Number.isFinite(Next) && Next > 0 ? Next : Seq + 1;
        } catch {
          if (Cancelled) return;
          Seq = 0;
          await new Promise(R => window.setTimeout(R, 1000));
        }
        const Wait = 100 - (performance.now() - Started);
        if (Wait > 0) await new Promise(R => window.setTimeout(R, Wait));
      }
    };
    void Run();
    return () => { Cancelled = true; Abort.abort(); if (Url) URL.revokeObjectURL(Url); };
  }, []);
  // The cursor's coordinates: the bridge's depth and desk position (cm) under the pointer, about 10 readings a second.
  const FrameBox = useRef<HTMLDivElement>(null), Natural = useRef<{ W: number; H: number } | null>(null);
  const Hover = useRef<{ U: number; V: number; X: number; Y: number } | null>(null);
  const [Cursor, SetCursor] = useState<{ X: number; Y: number; Text: string } | null>(null);
  const [Hovering, SetHovering] = useState(false);
  useEffect(() => {
    if (!Hovering) { SetCursor(null); return; }
    let Cancelled = false;
    const Abort = new AbortController();
    const Run = async () => {
      while (!Cancelled) {
        const Started = performance.now(), At = Hover.current;
        if (At) {
          try {
            const Response = await fetch(`${DepthAtUrl}?u=${At.U.toFixed(1)}&v=${At.V.toFixed(1)}`, { cache: "no-store", signal: Abort.signal });
            const Reading = await Response.json() as { ok: boolean; depth_cm?: number; display_cm?: { x: number; y: number; z: number }; error?: string };
            const P = Reading.display_cm;
            const Text = !Reading.ok || typeof Reading.depth_cm !== "number" ? "No depth here"
              : P ? `X ${P.x.toFixed(1)}  Y ${P.y.toFixed(1)}  Z ${P.z.toFixed(1)} cm` : `Depth ${Reading.depth_cm.toFixed(1)} cm`;
            const Now = Hover.current;
            if (!Cancelled && Now) SetCursor({ X: Now.X, Y: Now.Y, Text });
          } catch { if (Cancelled) return; }
        }
        const Wait = 100 - (performance.now() - Started);
        await new Promise(R => window.setTimeout(R, Math.max(0, Wait)));
      }
    };
    void Run();
    return () => { Cancelled = true; Abort.abort(); };
  }, [Hovering]);
  const TrackHover = (Event: ReactPointerEvent<HTMLDivElement>) => {
    const Box = FrameBox.current?.getBoundingClientRect(), N = Natural.current;
    if (!Box || !N) return;
    const X = Event.clientX - Box.left, Y = Event.clientY - Box.top;
    Hover.current = { U: X / Box.width * N.W, V: Y / Box.height * N.H, X: X / Box.width * 100, Y: Y / Box.height * 100 };
    SetCursor(Previous => Previous ? { ...Previous, X: X / Box.width * 100, Y: Y / Box.height * 100 } : Previous);
    SetHovering(true);
  };
  const { Look, Measured } = useMemo(() => LatestLook(Events), [Events]);
  // The grid point is in the image Qwen saw, which the control tab mirrors in the Facing view; the frame here is not.
  const X = (Point: [number, number]) => (Mirrored ? 1000 - Point[0] : Point[0]) / 10;
  const Place = (Point: [number, number]) => ({ left: `${X(Point)}%`, top: `${Point[1] / 10}%` });
  // A label near a side edge hangs inward so it stays on screen.
  const Edge = (Point: [number, number]) => X(Point) > 78 ? " showcase-edge-right" : X(Point) < 22 ? " showcase-edge-left" : "";
  return (
    <div className="showcase showcase-camera">
      <div className="showcase-frame" ref={FrameBox} onPointerMove={TrackHover} onPointerLeave={() => { Hover.current = null; SetHovering(false); }}
        style={{ aspectRatio: String(Aspect), width: `min(100vw, calc(100vh * ${Aspect.toFixed(4)}))`, cursor: "crosshair" }}>
        {Src ? <img src={Src} alt="" onLoad={Event => { const I = Event.currentTarget; if (I.naturalWidth && I.naturalHeight) { SetAspect(I.naturalWidth / I.naturalHeight); Natural.current = { W: I.naturalWidth, H: I.naturalHeight }; } }} /> : null}
        {Overlay ? <img src={Overlay} alt="" style={{ position: "absolute", inset: 0, width: "100%", height: "100%", opacity: 0.55, pointerEvents: "none" }} /> : null}
        {Cursor ? <div style={{ position: "absolute", left: `${Cursor.X}%`, top: `${Cursor.Y}%`, transform: `translate(${Cursor.X > 60 ? "calc(-100% - 14px)" : "14px"}, 14px)`,
          background: "rgba(0,0,0,0.75)", color: "#fff", font: "600 16px/1.3 ui-monospace, Consolas, monospace", padding: "4px 8px", borderRadius: 6,
          whiteSpace: "nowrap", pointerEvents: "none", zIndex: 5 }}>{Cursor.Text}</div> : null}
        {Look ? <>
          <div className={`showcase-target${Edge(Look.Point)}`} style={Place(Look.Point)}><i /><span>{Look.Label}</span></div>
          {Look.Dest ? <div className={`showcase-target showcase-dest${Edge(Look.Dest.Point)}`} style={Place(Look.Dest.Point)}><i /><span>{Look.Dest.Label}</span></div> : null}
        </> : null}
      </div>
      {Look ? <div className="showcase-caption">
        <strong>{Look.Item !== null ? `Item ${Look.Item}: ` : ""}{Look.Label}</strong>
        {Look.Trash !== null ? <span>{Look.Trash ? "trash" : "keep"}</span> : null}
        {Look.Dest ? <span>→ {Look.Dest.Label}</span> : null}
        {Measured ? <span>{Measured}</span> : null}
      </div> : null}
      {Note ? <div className="showcase-note">{Note}</div> : null}
    </div>
  );
}

export default function ShowcaseDisplay({ Kind }: { Kind: ShowcaseKind }) {
  useEffect(() => { document.title = `Clancy · ${Kind}`; document.body.classList.add("showcase-body"); }, [Kind]);
  if (Kind === "cad") return <CadView />;
  if (Kind === "camera") return <CameraView />;
  return <ReasoningView />;
}
