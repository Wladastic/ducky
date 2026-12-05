import { useEffect, useMemo, useRef, useState } from "react";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { Eye, EyeOff } from "lucide-react";
import type { AssemblyInfo, AssemblyModel, AssemblyPart } from "../shared/contracts.ts";

interface Picked { key: string; model: string; part: AssemblyPart }
interface Shown { id: string; info: AssemblyInfo }
interface Viewer {
  show: (models: Shown[]) => void;
  select: (key?: string) => void;
  setHidden: (cats: Set<string>, parts: Set<string>) => void;
  setExplode: (f: number) => void;
}

const partKey = (model: string, node: string) => `${model}:${node}`;
const GAP = 0.05; // metres between models side by side

function stored<T>(name: string, fallback: T): T {
  try {
    const v = localStorage.getItem(name);
    return v ? (JSON.parse(v) as T) : fallback;
  } catch {
    return fallback;
  }
}
function store(name: string, value: unknown) {
  try {
    localStorage.setItem(name, JSON.stringify(value));
  } catch {
    // storage blocked: the view just forgets on reload
  }
}

/** Three.js scene with any number of models next to each other along x. */
function createViewer(el: HTMLDivElement, onPick: (key?: string) => void, onError: (msg: string) => void) {
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.setSize(el.clientWidth, el.clientHeight);
  el.appendChild(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x14171c);
  const camera = new THREE.PerspectiveCamera(40, el.clientWidth / el.clientHeight, 0.005, 20);
  camera.position.set(0.35, 0.25, 0.35);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  scene.add(new THREE.HemisphereLight(0xffffff, 0x334455, 1.6));
  const sun = new THREE.DirectionalLight(0xffffff, 1.6);
  sun.position.set(1, 2, 1.5);
  scene.add(sun);
  const grid = new THREE.GridHelper(2, 80, 0x2e3540, 0x232830);
  scene.add(grid);
  const root = new THREE.Group();
  root.rotation.x = -Math.PI / 2; // GLBs are Z up
  scene.add(root);

  interface Loaded {
    group: THREE.Group;
    nodes: Map<string, { obj: THREE.Object3D; category: string; home: THREE.Vector3; dir: THREE.Vector3 }>;
  }
  const loaded = new Map<string, Loaded | "loading">();
  let order: string[] = [];
  let hidden = { cats: new Set<string>(), parts: new Set<string>() };
  let explode = 0;
  let selected: THREE.Object3D | undefined;
  let fitPending = true;

  const setEmissive = (obj: THREE.Object3D | undefined, on: boolean) => {
    obj?.traverse((m) => {
      const mesh = m as THREE.Mesh;
      if (mesh.isMesh) (mesh.material as THREE.MeshStandardMaterial).emissive.setHex(on ? 0x5a3a00 : 0x000000);
    });
  };
  const applyHidden = () => {
    for (const l of loaded.values()) {
      if (l === "loading") continue;
      for (const [k, n] of l.nodes) n.obj.visible = !hidden.cats.has(n.category) && !hidden.parts.has(k);
    }
  };
  const applyExplode = () => {
    for (const l of loaded.values()) {
      if (l === "loading") continue;
      for (const n of l.nodes.values()) n.obj.position.copy(n.home).addScaledVector(n.dir, explode);
    }
  };
  const layout = () => {
    const groups = order.map((id) => loaded.get(id)).filter((l): l is Loaded => !!l && l !== "loading");
    let cursor = 0;
    const spans: [THREE.Group, number][] = [];
    for (const l of groups) {
      l.group.position.set(0, 0, 0);
      const box = new THREE.Box3().setFromObject(l.group);
      l.group.position.z = -box.min.y; // root z is world up: every model stands on the grid
      spans.push([l.group, cursor - box.min.x]);
      cursor += box.max.x - box.min.x + GAP;
    }
    const shift = (cursor - GAP) / 2;
    for (const [group, x] of spans) group.position.x = x - shift; // root x is world x
    if (!groups.length) return;
    const all = new THREE.Box3().setFromObject(root);
    grid.position.y = 0;
    if (fitPending) {
      fitPending = false;
      const center = all.getCenter(new THREE.Vector3());
      const size = all.getSize(new THREE.Vector3()).length();
      controls.target.copy(center);
      camera.position.copy(center).add(new THREE.Vector3(0.6, 0.45, 0.75).multiplyScalar(size));
      camera.near = size / 200;
      camera.far = size * 20;
      camera.updateProjectionMatrix();
    }
  };

  const load = (id: string, info: AssemblyInfo) => {
    loaded.set(id, "loading");
    new GLTFLoader().load(`/api/assembly/${id}/glb`, (gltf) => {
      if (loaded.get(id) !== "loading") return; // removed while loading
      const group = new THREE.Group();
      group.add(gltf.scene);
      root.add(group);
      const byName = new Map(Object.keys(info.parts).map((n) => [THREE.PropertyBinding.sanitizeNodeName(n), n]));
      const nodes: Loaded["nodes"] = new Map();
      gltf.scene.traverse((o) => {
        const mesh = o as THREE.Mesh;
        if (mesh.isMesh) mesh.material = (mesh.material as THREE.Material).clone(); // own material per part for highlighting
        const node = info.parts[o.name] ? o.name : byName.get(o.name);
        if (node && !o.userData.partKey) {
          o.userData.partKey = partKey(id, node);
          nodes.set(o.userData.partKey, { obj: o, category: info.parts[node].category, home: o.position.clone(), dir: new THREE.Vector3() });
        }
      });
      root.updateMatrixWorld(true);
      const center = new THREE.Box3().setFromObject(gltf.scene).getCenter(new THREE.Vector3());
      for (const n of nodes.values()) {
        const c = new THREE.Box3().setFromObject(n.obj).getCenter(new THREE.Vector3());
        const parent = n.obj.parent ?? gltf.scene;
        n.dir.copy(parent.worldToLocal(c.clone())).sub(parent.worldToLocal(center.clone())); // explode in the parent frame
      }
      loaded.set(id, { group, nodes });
      fitPending = true;
      applyHidden();
      applyExplode();
      layout();
    }, undefined, () => {
      loaded.delete(id);
      onError(`${id}.glb could not be loaded`);
    });
  };

  const dispose = (group: THREE.Group) => {
    group.traverse((o) => {
      const mesh = o as THREE.Mesh;
      if (mesh.isMesh) {
        mesh.geometry.dispose();
        (mesh.material as THREE.Material).dispose();
      }
    });
    root.remove(group);
  };

  const findNode = (key?: string) => {
    if (!key) return undefined;
    for (const l of loaded.values()) if (l !== "loading" && l.nodes.has(key)) return l.nodes.get(key)!.obj;
    return undefined;
  };
  const shownChain = (o: THREE.Object3D | null) => {
    for (let p = o; p; p = p.parent) if (!p.visible) return false;
    return true;
  };

  const viewer: Viewer = {
    show: (models) => {
      const ids = models.map((m) => m.id);
      for (const [id, l] of [...loaded]) {
        if (ids.includes(id)) continue;
        if (l !== "loading") dispose(l.group);
        loaded.delete(id);
        fitPending = true;
      }
      for (const m of models) if (!loaded.has(m.id)) load(m.id, m.info);
      if (ids.join() !== order.join()) fitPending = true;
      order = ids;
      layout();
    },
    select: (key) => {
      setEmissive(selected, false);
      selected = findNode(key);
      setEmissive(selected, true);
      if (selected) controls.target.copy(new THREE.Box3().setFromObject(selected).getCenter(new THREE.Vector3()));
    },
    setHidden: (cats, parts) => {
      hidden = { cats, parts };
      applyHidden();
    },
    setExplode: (f) => {
      explode = f;
      applyExplode();
    },
  };

  const ray = new THREE.Raycaster();
  let down: { x: number; y: number } | undefined;
  const onDown = (e: PointerEvent) => { down = { x: e.clientX, y: e.clientY }; };
  const onUp = (e: PointerEvent) => {
    if (!down || Math.hypot(e.clientX - down.x, e.clientY - down.y) > 4) return; // a drag rotates, a click picks
    const r = renderer.domElement.getBoundingClientRect();
    ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), camera);
    let key: string | undefined;
    for (const hit of ray.intersectObjects(root.children, true)) {
      if (!shownChain(hit.object)) continue;
      for (let o: THREE.Object3D | null = hit.object; o; o = o.parent) {
        if (o.userData.partKey) {
          key = o.userData.partKey;
          break;
        }
      }
      if (key) break;
    }
    onPick(key);
  };
  renderer.domElement.addEventListener("pointerdown", onDown);
  renderer.domElement.addEventListener("pointerup", onUp);
  const ro = new ResizeObserver(() => {
    camera.aspect = el.clientWidth / el.clientHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(el.clientWidth, el.clientHeight);
  });
  ro.observe(el);
  let raf = 0;
  const loop = () => { controls.update(); renderer.render(scene, camera); raf = requestAnimationFrame(loop); };
  loop();
  const destroy = () => {
    cancelAnimationFrame(raf);
    ro.disconnect();
    controls.dispose();
    for (const l of loaded.values()) if (l !== "loading") dispose(l.group);
    renderer.dispose();
    el.removeChild(renderer.domElement);
  };
  return { viewer, destroy };
}

export function AssemblyTab() {
  const mount = useRef<HTMLDivElement>(null);
  const viewer = useRef<Viewer>(undefined);
  const [models, setModels] = useState<AssemblyModel[]>();
  const [shownIds, setShownIds] = useState<string[]>(() => stored("assembly.shown", ["mf90"]));
  const [infos, setInfos] = useState<Record<string, AssemblyInfo>>({});
  const [error, setError] = useState<string>();
  const [picked, setPicked] = useState<Picked>();
  const [hiddenCats, setHiddenCats] = useState<Set<string>>(new Set());
  const [hiddenParts, setHiddenParts] = useState<Set<string>>(() => new Set(stored<string[]>("assembly.hiddenParts", [])));
  const [explode, setExplode] = useState(0);
  const [filter, setFilter] = useState("");
  const infosRef = useRef(infos);
  infosRef.current = infos;

  useEffect(() => {
    fetch("/api/assembly/models").then((r) => r.json() as Promise<AssemblyModel[]>).then((list) => {
      setModels(list);
      if (!list.length) setError("No 3D models built: run hardware/generators/assembly_glb.py");
      setShownIds((ids) => {
        const valid = ids.filter((id) => list.some((m) => m.id === id));
        return valid.length ? valid : list.slice(0, 1).map((m) => m.id);
      });
    }).catch(() => setError("Model list not reachable"));
  }, []);

  useEffect(() => {
    for (const id of shownIds) {
      if (infosRef.current[id]) continue;
      fetch(`/api/assembly/${id}/parts`).then((r) => (r.ok ? r.json() : Promise.reject(new Error(`${id}.json fehlt`))))
        .then((info: AssemblyInfo) => setInfos((prev) => ({ ...prev, [id]: info })))
        .catch((e: Error) => setError(e.message));
    }
    store("assembly.shown", shownIds);
  }, [shownIds]);

  useEffect(() => {
    const el = mount.current;
    if (!el) return;
    const { viewer: v, destroy } = createViewer(el, (key) => {
      if (!key) {
        setPicked(undefined);
        viewer.current?.select(undefined);
        return;
      }
      const [model, ...rest] = key.split(":");
      const part = infosRef.current[model]?.parts[rest.join(":")];
      setPicked(part ? { key, model, part } : undefined);
      viewer.current?.select(key);
    }, setError);
    viewer.current = v;
    return () => {
      viewer.current = undefined;
      destroy();
    };
  }, []);

  useEffect(() => {
    viewer.current?.show(shownIds.filter((id) => infos[id]).map((id) => ({ id, info: infos[id] })));
  }, [shownIds, infos]);
  useEffect(() => {
    viewer.current?.setHidden(hiddenCats, hiddenParts);
    store("assembly.hiddenParts", [...hiddenParts]);
  }, [hiddenCats, hiddenParts]);
  useEffect(() => { viewer.current?.setExplode(explode); }, [explode]);
  useEffect(() => {
    if (picked && !shownIds.includes(picked.model)) {
      setPicked(undefined);
      viewer.current?.select(undefined);
    }
  }, [shownIds, picked]);

  const colors = useMemo(() => {
    const out: Record<string, number[]> = {};
    for (const id of shownIds) Object.assign(out, infos[id]?.colors ?? {});
    return out;
  }, [shownIds, infos]);

  const sections = useMemo(() => {
    const f = filter.toLowerCase();
    return shownIds.filter((id) => infos[id]).map((id) => ({
      id,
      title: infos[id].title ?? id,
      parts: Object.entries(infos[id].parts)
        .filter(([node, p]) => !p.label.startsWith("unassigned")
          && (p.label.toLowerCase().includes(f) || node.toLowerCase().includes(f) || (p.file ?? "").toLowerCase().includes(f)))
        .sort((a, b) => a[1].category.localeCompare(b[1].category) || a[1].label.localeCompare(b[1].label)),
    }));
  }, [shownIds, infos, filter]);

  const chip = (cat: string) => {
    const c = colors[cat];
    return <span className="chip" style={{ background: c ? `rgb(${c.join(",")})` : "#888" }} />;
  };
  const pick = (model: string, node: string) => {
    const key = partKey(model, node);
    setPicked({ key, model, part: infos[model].parts[node] });
    viewer.current?.select(key);
  };
  const togglePart = (key: string) => {
    const h = new Set(hiddenParts);
    if (h.has(key)) h.delete(key); else h.add(key);
    setHiddenParts(h);
  };
  const toggleModel = (id: string, on: boolean) =>
    setShownIds((ids) => (on ? (models ?? []).map((m) => m.id).filter((m) => m === id || ids.includes(m)) : ids.filter((m) => m !== id)));
  const several = shownIds.length > 1;

  return (
    <main className="assembly">
      <div className="three" ref={mount}>{error && <div className="error" onClick={() => setError(undefined)}>{error}</div>}</div>
      <aside>
        <div className="models">
          <span className="muted">Models side by side</span>
          {(models ?? []).map((m) => (
            <label key={m.id}>
              <input type="checkbox" checked={shownIds.includes(m.id)} onChange={(e) => toggleModel(m.id, e.target.checked)} /> {m.title}
            </label>
          ))}
        </div>
        {picked ? (
          <div className="card active">
            <div className="card-head"><strong>{picked.part.label}</strong>{chip(picked.part.category)}</div>
            {several && <p>{infos[picked.model]?.title ?? picked.model}</p>}
            <p>{picked.part.category}</p>
            {picked.part.file ? <p className="file">{picked.part.file}{picked.part.count > 1 ? `  (${picked.part.count}× in total)` : ""}</p>
              : <p className="hint">not printed</p>}
            {picked.part.original && <p className="hint">replaces {picked.part.original}</p>}
            {picked.part.joint && <p className="hint">joint {picked.part.joint}</p>}
            {picked.part.fit_mm !== undefined && <p className="hint">fit in the model ±{picked.part.fit_mm} mm</p>}
            {picked.part.source && <p className="hint">{picked.part.source}</p>}
            <button onClick={() => togglePart(picked.key)}>
              {hiddenParts.has(picked.key) ? <><Eye size={14} /> Show</> : <><EyeOff size={14} /> Hide</>}
            </button>
          </div>
        ) : <p className="hint">Click a part. Drag rotates, wheel zooms, right-drag pans.</p>}
        <div className="cats">
          {Object.keys(colors).map((cat) => (
            <label key={cat}>
              <input type="checkbox" checked={!hiddenCats.has(cat)} onChange={(e) => {
                const h = new Set(hiddenCats);
                if (e.target.checked) h.delete(cat); else h.add(cat);
                setHiddenCats(h);
              }} /> {chip(cat)} {cat}
            </label>
          ))}
        </div>
        <label className="explode">Pull apart
          <input type="range" min={0} max={1.5} step={0.05} value={explode} onChange={(e) => setExplode(Number(e.target.value))} />
        </label>
        <input className="search" placeholder="Search part or file …" value={filter} onChange={(e) => setFilter(e.target.value)} />
        {hiddenParts.size > 0 && (
          <button onClick={() => setHiddenParts(new Set())}><Eye size={14} /> Show all parts ({hiddenParts.size} hidden)</button>
        )}
        <div className="parts">
          {sections.map((s) => (
            <div key={s.id}>
              {several && <div className="parts-head">{s.title}</div>}
              {s.parts.map(([node, p]) => {
                const key = partKey(s.id, node);
                const off = hiddenParts.has(key);
                return (
                  <div key={key} className={`part-row ${off ? "off" : ""}`}>
                    <button className="eye" title={off ? "Show" : "Hide"} onClick={() => togglePart(key)}>
                      {off ? <EyeOff size={14} /> : <Eye size={14} />}
                    </button>
                    <button className={picked?.key === key ? "on" : ""} onClick={() => pick(s.id, node)}>
                      {chip(p.category)} {p.label}
                    </button>
                  </div>
                );
              })}
            </div>
          ))}
        </div>
      </aside>
    </main>
  );
}
