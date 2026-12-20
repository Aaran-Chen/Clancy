import React from "react";
import ReactDOM from "react-dom/client";
import App from "./App";
import { InstallPasswordFetch } from "./lib/RemoteAccess";
import { InstallShowcaseHost, ShowcaseDisplayKind } from "./lib/Showcase";
import ShowcaseDisplay from "./components/ShowcaseDisplay";
import "@fontsource/play/latin-400.css";
import "@fontsource/play/latin-700.css";
import "./styles.css";
import "./components/ArcadeHud.css";
import "./components/SynthwaveTheme.css";
import "./components/ManualHud.css";
import "./components/UxFixes.css";

// Another device's requests to the robot's PC carry the arm password typed there (nothing changes on this PC).
InstallPasswordFetch();

// ?display=reasoning|camera|cad: a read-only demo window (components/ShowcaseDisplay.tsx). The control app (App) is
// never mounted there, so nothing connects the arms, sends a command or starts a task.
const DisplayKind = ShowcaseDisplayKind();
if (!DisplayKind) InstallShowcaseHost();

ReactDOM.createRoot(document.getElementById("root") as HTMLElement).render(
  <React.StrictMode>
    {DisplayKind ? <ShowcaseDisplay Kind={DisplayKind} /> : <App />}
  </React.StrictMode>,
);
