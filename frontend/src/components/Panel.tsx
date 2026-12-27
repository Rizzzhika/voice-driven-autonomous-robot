import type { ReactNode } from "react";

interface Props {
  title: string;
  badge?: ReactNode;
  tools?: ReactNode;
  maximized?: boolean;
  onToggleMax?: () => void;
  className?: string;
  children: ReactNode;
}

export function Panel({ title, badge, tools, maximized, onToggleMax, className = "", children }: Props) {
  return (
    <section className={`panel ${maximized ? "panel--max" : ""} ${className}`}>
      <header className="panel__head">
        <h2>{title}</h2>
        {badge}
        <div className="panel__tools">
          {tools}
          {onToggleMax && (
            <button
              className="icon-btn"
              onClick={onToggleMax}
              title={maximized ? "Minimize (Esc)" : "Maximize"}
              aria-label={maximized ? `Minimize ${title}` : `Maximize ${title}`}
            >
              {maximized ? <MinIcon /> : <MaxIcon />}
            </button>
          )}
        </div>
      </header>
      <div className="panel__body">{children}</div>
    </section>
  );
}

const MaxIcon = () => (
  <svg width="16" height="16" viewBox="0 0 16 16" fill="none" stroke="currentColor" strokeWidth="1.8">
    <path d="M2 6V2h4M10 2h4v4M14 10v4h-4M6 14H2v-4" />
  </svg>
);
const MinIcon = () => (
  <svg width="16" height="16" viewBox="0 0 16 16" fill="none" stroke="currentColor" strokeWidth="1.8">
    <path d="M6 2v4H2M14 6h-4V2M10 14v-4h4M2 10h4v4" />
  </svg>
);
