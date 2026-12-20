import type { WristFrame } from "./ClancyQuick";

// The wrist camera (C920 on the right gripper, 2026-12-14), served by the bridge (back end/WristCamera.py): the newest
// frame as a data URL for Qwen, or null when there is none fresh (no camera, it stopped, the bridge is older, a slow
// answer). Never throws and never waits long: a capture without it runs exactly as before.
export const WristFrameTimeoutMs = 1500;
export const WristFrameMaxAgeS = 2;

export async function FetchWristFrame(ApiUrl: string, TimeoutMs = WristFrameTimeoutMs, MaxAgeS = WristFrameMaxAgeS): Promise<WristFrame | null> {
  const Control = new AbortController();
  const Timer = setTimeout(() => Control.abort(), TimeoutMs);
  try {
    const Response = await fetch(`${ApiUrl}/wristcam/frame.jpg?after=0`, { cache: "no-store", signal: Control.signal });
    if (Response.status !== 200) return null;
    const AgeText = Response.headers.get("X-Frame-Age-S"), SeqText = Response.headers.get("X-Frame-Seq");
    const Age = AgeText == null ? NaN : Number(AgeText), Seq = SeqText == null ? NaN : Number(SeqText);
    if (Number.isFinite(Age) && Age > MaxAgeS) return null;
    const Data = await Response.blob();
    const Url = await new Promise<string>((Done, Fail) => {
      const Reader = new FileReader();
      Reader.onload = () => Done(String(Reader.result));
      Reader.onerror = () => Fail(Reader.error);
      Reader.readAsDataURL(Data);
    });
    if (!Url.startsWith("data:image/")) return null;
    return { Image: Url, AgeS: Number.isFinite(Age) ? Math.round(Age * 1000) / 1000 : null, Seq: Number.isFinite(Seq) ? Seq : null };
  } catch {
    return null;
  } finally {
    clearTimeout(Timer);
  }
}
