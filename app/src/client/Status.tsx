import { Fragment, useEffect, useState, type ReactNode } from "react";
import { api } from "./api.ts";

/** **bold** and `code` inside a line. */
function inline(text: string): ReactNode[] {
  return text.split(/(\*\*[^*]+\*\*|`[^`]+`)/g).filter(Boolean).map((part, i) => {
    if (part.startsWith("**") && part.endsWith("**")) return <strong key={i}>{part.slice(2, -2)}</strong>;
    if (part.startsWith("`") && part.endsWith("`")) return <code key={i}>{part.slice(1, -1)}</code>;
    return <Fragment key={i}>{part}</Fragment>;
  });
}

const cells = (line: string) => line.trim().replace(/^\||\|$/g, "").split("|").map((c) => c.trim());

/** Just enough Markdown for STATUS.md and TEST_WIRING.md: headings, bullets (with [ ] / [x]), numbered lists,
 *  tables, fenced code, paragraphs. */
export function renderMarkdown(md: string): ReactNode[] {
  const out: ReactNode[] = [];
  let items: ReactNode[] = [];
  let ordered = false;
  let table: string[][] = [];
  let code: string[] | null = null;
  const flush = () => {
    if (items.length) out.push(ordered ? <ol key={`l${out.length}`}>{items}</ol> : <ul key={`l${out.length}`}>{items}</ul>);
    items = [];
    if (table.length) {
      const [head, ...body] = table;
      out.push(
        <table key={`t${out.length}`}>
          <thead><tr>{head.map((c, j) => <th key={j}>{inline(c)}</th>)}</tr></thead>
          <tbody>{body.map((r, k) => <tr key={k}>{r.map((c, j) => <td key={j}>{inline(c)}</td>)}</tr>)}</tbody>
        </table>,
      );
      table = [];
    }
  };
  md.split("\n").forEach((raw, i) => {
    const line = raw.trimEnd();
    if (code) {
      if (line.startsWith("```")) { out.push(<pre key={i}>{code.join("\n")}</pre>); code = null; } else code.push(raw);
      return;
    }
    if (line.startsWith("```")) { flush(); code = []; return; }
    if (line.trimStart().startsWith("|")) {
      if (items.length) flush();
      if (!/^\s*\|[\s|:-]+\|\s*$/.test(line)) table.push(cells(line));  // skip the |---| row
      return;
    }
    const h = /^(#{1,3})\s+(.*)$/.exec(line);
    const li = /^\s*[-*]\s+(\[[ xX]\]\s+)?(.*)$/.exec(line);
    const ol = /^\s*\d+\.\s+(.*)$/.exec(line);
    if (h) {
      flush();
      const level = h[1].length;
      out.push(level === 1 ? <h2 key={i}>{inline(h[2])}</h2> : level === 2 ? <h3 key={i}>{inline(h[2])}</h3> : <h4 key={i}>{inline(h[2])}</h4>);
    } else if (li || ol) {
      if (table.length || (items.length && ordered !== !!ol)) flush();
      ordered = !!ol;
      const box = li?.[1]?.trim();
      items.push(
        <li key={i} className={box ? (box === "[ ]" ? "todo" : "done") : undefined}>
          {box && <span className="box">{box === "[ ]" ? "☐" : "☑"}</span>}
          {inline(li ? li[2] : ol![1])}
        </li>,
      );
    } else if (line.trim()) {
      flush();
      out.push(<p key={i}>{inline(line)}</p>);
    } else {
      flush();
    }
  });
  if (code) out.push(<pre key="end">{(code as string[]).join("\n")}</pre>);
  flush();
  return out;
}

/** A Markdown file from the server, polled every 5 s. */
function DocTab({ name, load }: { name: string; load: () => Promise<{ text: string; mtime: number }> }) {
  const [text, setText] = useState("");
  const [mtime, setMtime] = useState(0);
  const [error, setError] = useState<string>();
  useEffect(() => {
    let alive = true;
    const get = () => load()
      .then((s) => { if (alive) { setText(s.text); setMtime(s.mtime); setError(undefined); } })
      .catch((e: Error) => alive && setError(e.message));
    void get();
    const timer = setInterval(get, 5000);
    return () => { alive = false; clearInterval(timer); };
  }, [load]);
  return (
    <section className="status-doc">
      {error && <p className="error">{error}</p>}
      {mtime > 0 && <p className="muted">{name} · changed {new Date(mtime).toLocaleString()}</p>}
      {renderMarkdown(text)}
    </section>
  );
}

/** STATUS.md: where the project stands. */
export function StatusTab() {
  return <DocTab name="STATUS.md" load={api.projectStatus} />;
}

/** Test wiring (TEST_WIRING.md) or the trunk wiring plan (ducky_wiring.html). */
export function WiringTab() {
  const [view, setView] = useState<"test" | "plan">("test");
  return (
    <div className="wiring">
      <div className="wiring-switch">
        <button className={view === "test" ? "on" : ""} onClick={() => setView("test")}>Test wiring</button>
        <button className={view === "plan" ? "on" : ""} onClick={() => setView("plan")}>Trunk wiring plan</button>
      </div>
      {view === "test"
        ? <DocTab name="hardware/wiring/TEST_WIRING.md" load={api.wiring} />
        : <iframe className="wiring-plan" src="/api/wiring-plan" title="Trunk wiring plan" />}
    </div>
  );
}
