import { useId, useState, type ReactNode } from "react";
import { ChevronDown, ChevronRight } from "lucide-react";
import { ReadDashboardSetting, SaveDashboardSetting, type DashboardMode } from "../lib/DashboardLayout";

type DashboardSectionProps = {
  SectionId: string;
  Title: string;
  Mode: DashboardMode;
  Detail?: ReactNode;
  Actions?: ReactNode;
  ClassName?: string;
  Hidden?: boolean;
  /** Its readouts are not live (the arm or the bridge is offline): dimmed, and the heading's detail says offline. */
  Stale?: boolean;
  children: ReactNode;
};

export default function DashboardSection({ SectionId, Title, Mode, Detail, Actions, ClassName = "", Hidden, Stale = false, children }: DashboardSectionProps) {
  const ContentId = useId();
  const [Collapsed, SetCollapsed] = useState(() => ({
    Manual: ReadDashboardSetting(`Manual.${SectionId}.Collapsed`) === true,
    Ai: ReadDashboardSetting(`Ai.${SectionId}.Collapsed`) === true,
  }));
  const Minimized = Collapsed[Mode];
  const Toggle = () => {
    SetCollapsed(Previous => ({ ...Previous, [Mode]: !Minimized }));
    SaveDashboardSetting(`${Mode}.${SectionId}.Collapsed`, !Minimized);
  };
  return (
    <section className={`dashboard-section command-panel ${ClassName}`} data-section={SectionId} data-minimized={Minimized} data-stale={Stale || undefined} hidden={Hidden}>
      <div className="panel-heading">
        <button className="section-toggle" type="button" onClick={Toggle} aria-expanded={!Minimized}
          aria-controls={ContentId} aria-label={`${Minimized ? "Restore" : "Minimize"} ${Title}`}
          data-tip={Minimized ? `Opens the ${Title} panel again.` : `Collapses the ${Title} panel to its heading to make room for the others.`}>
          {Minimized ? <ChevronRight size={14} /> : <ChevronDown size={14} />}
          <span>{Title}</span>
        </button>
        {Stale ? <small className="section-offline" title="Not live: the last values the arm reported.">offline</small>
          : Detail && <small title={typeof Detail === "string" ? Detail : undefined}>{Detail}</small>}
        {Actions}
      </div>
      <div id={ContentId} className="dashboard-section-content" hidden={Minimized}>{children}</div>
    </section>
  );
}
