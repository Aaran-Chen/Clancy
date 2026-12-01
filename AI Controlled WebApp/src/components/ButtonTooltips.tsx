import { useEffect, useRef } from "react";
import "./ButtonTooltips.css";

/* One tooltip layer for every button in the app (mounted once in App): hovering a button, or focusing one from the
   keyboard, shows a small popup saying what it does. The text is the button's data-tip, else its aria-label; a button
   with neither shows nothing. Buttons carry data-tip instead of title, so the browser's own tooltip never shows twice.
   The popup is a manual popover, so it sits in the top layer: above the floating camera, open popovers and a full
   screen 3D view. Placed inside .dashboard-app, it takes the mode's theme colours. */
const Anchors = "button, [role='button']";
const ShowDelayMs = 450, HideDelayMs = 90, WarmMs = 500, Margin = 8, Gap = 8;

export function TipText(Element: Element): string | null {
  const Text = Element.getAttribute("data-tip") ?? Element.getAttribute("aria-label");
  return Text?.trim() || null;
}

export default function ButtonTooltips() {
  const TipRef = useRef<HTMLDivElement>(null);
  useEffect(() => {
    const Tip = TipRef.current;
    if (!Tip || typeof Tip.showPopover !== "function") return;
    let Anchor: Element | null = null, Shown = false, LastHidden = -Infinity;
    let ShowTimer = 0, HideTimer = 0, Watch = 0;
    // Pressed: the anchor clicked last. It shows no tip until the pointer leaves it, so a click never brings one up.
    let Pressed: Element | null = null;
    // Where the last press was: until the pointer moves away from there, no tip comes up under it (the page changing
    // beneath a resting pointer after a click is not a hover).
    let QuietAt: { X: number; Y: number } | null = null;
    const Observer = new MutationObserver(() => { if (Shown) Render(); });
    const AnchorOf = (Target: EventTarget | null) => Target instanceof Element ? Target.closest(Anchors) : null;
    function Hide() {
      window.clearTimeout(ShowTimer); window.clearTimeout(HideTimer); window.clearInterval(Watch);
      Observer.disconnect();
      if (Shown) { LastHidden = performance.now(); try { Tip!.hidePopover(); } catch { /* Already hidden. */ } }
      Shown = false; Anchor = null; Tip!.textContent = ""; delete Tip!.dataset.side;
    }
    // Writes the anchor's current text and places the tip beside it: above, or below where there is no room above,
    // kept inside the window.
    function Render() {
      const Text = Anchor && Anchor.isConnected ? TipText(Anchor) : null;
      const Box = Anchor?.getBoundingClientRect();
      if (!Text || !Box || (Box.width === 0 && Box.height === 0)) { Hide(); return; }
      if (Tip!.textContent !== Text) Tip!.textContent = Text;
      const Width = Tip!.offsetWidth, Height = Tip!.offsetHeight;
      const Below = Box.top - Gap - Height < Margin && Box.bottom + Gap + Height <= window.innerHeight - Margin;
      const Top = Below ? Box.bottom + Gap : Math.max(Margin, Box.top - Gap - Height);
      const Centre = Box.left + Box.width / 2;
      const Left = Math.min(Math.max(Margin, Centre - Width / 2), Math.max(Margin, window.innerWidth - Margin - Width));
      Tip!.style.left = `${Math.round(Left)}px`; Tip!.style.top = `${Math.round(Top)}px`;
      Tip!.style.setProperty("--tip-arrow-x", `${Math.round(Math.min(Math.max(10, Centre - Left), Width - 10))}px`);
      Tip!.dataset.side = Below ? "bottom" : "top";
    }
    function Show(Next: Element) {
      window.clearTimeout(ShowTimer); window.clearTimeout(HideTimer);
      if (!TipText(Next)) { Hide(); return; }
      Anchor = Next;
      Observer.disconnect();
      Observer.observe(Next, { attributes: true, attributeFilter: ["data-tip", "aria-label"] });
      if (!Shown) {
        Tip!.style.visibility = "hidden";
        try { Tip!.showPopover(); } catch { /* Shown already. */ }
        Shown = true;
      } else {
        // Back on top of the top layer: a popover or full screen opened since it was shown.
        try { Tip!.hidePopover(); Tip!.showPopover(); } catch { /* Kept as is. */ }
      }
      Render();
      if (Shown) Tip!.style.visibility = "";
      window.clearInterval(Watch);
      // The anchor can move, change its text or go away while the tip is up (a panel collapses, Hold becomes Coast). A tip
      // never sticks: once its button is neither under the pointer nor keyboard-focused (the layout moved it away, it
      // was removed), it goes.
      Watch = window.setInterval(() => {
        if (!Shown) return;
        const Held = Anchor && Anchor.isConnected && (Anchor.matches(":hover") || (document.activeElement === Anchor && Anchor.matches(":focus-visible")));
        if (Held) Render(); else Hide();
      }, 250);
    }
    function Schedule(Next: Element, Delay: number) {
      window.clearTimeout(HideTimer);
      if (Next === Anchor && Shown) return;
      window.clearTimeout(ShowTimer);
      const Warm = Shown || performance.now() - LastHidden < WarmMs;
      ShowTimer = window.setTimeout(() => Show(Next), Warm ? 0 : Delay);
    }
    function Leave() {
      window.clearTimeout(ShowTimer);
      window.clearTimeout(HideTimer);
      HideTimer = window.setTimeout(Hide, HideDelayMs);
    }
    const PointerOver = (Event: PointerEvent) => {
      if (Event.pointerType === "touch") return;
      if (QuietAt && Math.hypot(Event.clientX - QuietAt.X, Event.clientY - QuietAt.Y) < 4) return;
      const Next = AnchorOf(Event.target);
      if (Pressed && Next !== Pressed) Pressed = null;
      if (!Next) { if (Anchor && document.activeElement !== Anchor) Leave(); return; }
      if (Next === Pressed) return;
      Schedule(Next, ShowDelayMs);
    };
    const PointerOut = (Event: PointerEvent) => {
      const From = AnchorOf(Event.target);
      if (!From || AnchorOf(Event.relatedTarget) === From) return;
      // The pressed button stays quiet until the pointer really leaves it: a button disabled under a resting pointer (Send to
      // AI while the AI works) reports a pointerout too, and its tip came up on its own when it was enabled again.
      if (From === Pressed) {
        const Box = From.getBoundingClientRect();
        if (Event.clientX < Box.left || Event.clientX > Box.right || Event.clientY < Box.top || Event.clientY > Box.bottom) Pressed = null;
      }
      if (From === Anchor && document.activeElement === Anchor && Anchor.matches(":focus-visible")) return;
      if (From === Anchor || !Shown) Leave();
    };
    const PointerDown = (Event: PointerEvent) => { Pressed = AnchorOf(Event.target); QuietAt = { X: Event.clientX, Y: Event.clientY }; Hide(); };
    const PointerMove = (Event: PointerEvent) => { if (QuietAt && Math.hypot(Event.clientX - QuietAt.X, Event.clientY - QuietAt.Y) >= 4) QuietAt = null; };
    const FocusIn = (Event: FocusEvent) => {
      const Next = AnchorOf(Event.target);
      if (!Next || Next === Pressed || !(Event.target as Element).matches(":focus-visible")) return;
      Schedule(Next, 150);
    };
    const FocusOut = (Event: FocusEvent) => { if (AnchorOf(Event.target) === Anchor && !Anchor?.matches(":hover")) Leave(); };
    const KeyDown = (Event: KeyboardEvent) => { if (Event.key === "Escape" && Shown) Hide(); };
    // A click (also one from the keyboard, Enter on a button) puts the tip away; the button stays quiet until left.
    const Click = (Event: MouseEvent) => { const Target = AnchorOf(Event.target); if (Target) Pressed = Target; if (Shown) Hide(); };
    const Reset = () => { if (Shown) Hide(); else window.clearTimeout(ShowTimer); };
    document.addEventListener("pointerover", PointerOver, true);
    document.addEventListener("pointerout", PointerOut, true);
    document.addEventListener("pointerdown", PointerDown, true);
    document.addEventListener("pointermove", PointerMove, { capture: true, passive: true });
    document.addEventListener("focusin", FocusIn, true);
    document.addEventListener("focusout", FocusOut, true);
    document.addEventListener("keydown", KeyDown, true);
    document.addEventListener("click", Click, true);
    document.addEventListener("scroll", Reset, true);
    document.addEventListener("fullscreenchange", Reset);
    window.addEventListener("resize", Reset);
    window.addEventListener("blur", Reset);
    return () => {
      Hide();
      document.removeEventListener("pointerover", PointerOver, true);
      document.removeEventListener("pointerout", PointerOut, true);
      document.removeEventListener("pointerdown", PointerDown, true);
      document.removeEventListener("pointermove", PointerMove, { capture: true });
      document.removeEventListener("focusin", FocusIn, true);
      document.removeEventListener("focusout", FocusOut, true);
      document.removeEventListener("keydown", KeyDown, true);
      document.removeEventListener("click", Click, true);
      document.removeEventListener("scroll", Reset, true);
      document.removeEventListener("fullscreenchange", Reset);
      window.removeEventListener("resize", Reset);
      window.removeEventListener("blur", Reset);
    };
  }, []);
  return <div ref={TipRef} className="button-tip" popover="manual" aria-hidden="true" />;
}
