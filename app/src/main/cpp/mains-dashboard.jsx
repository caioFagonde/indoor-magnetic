import { useState, useEffect, useRef, useCallback } from "react";
import {
  AreaChart, Area, LineChart, Line,
  XAxis, YAxis, Tooltip, ResponsiveContainer, Legend
} from "recharts";

// ─────────────────────────────────────────────────────────────
// THEME
// ─────────────────────────────────────────────────────────────
const C = {
  bg:       "#060810",
  panel:    "#0b0f1a",
  surface:  "#111826",
  lift:     "#17202e",
  border:   "rgba(40,180,255,0.11)",
  borderHi: "rgba(40,180,255,0.28)",
  cyan:     "#28b4ff",
  cyanGlow: "rgba(40,180,255,0.18)",
  amber:    "#ffb020",
  green:    "#00e896",
  red:      "#ff3355",
  purple:   "#b060ff",
  txtPri:   "#c8d8e8",
  txtSec:   "#4a6070",
  txtMono:  "#28b4ff",
  font:     "'Syne', sans-serif",
  mono:     "'JetBrains Mono', monospace",
};

// ─────────────────────────────────────────────────────────────
// MAGNETIC FIELD MODEL  (matches C++ richField())
// ─────────────────────────────────────────────────────────────
const PI2 = Math.PI * 2;
function magField(x, y) {
  const kx1 = PI2/12, ky1 = PI2/17;
  const kx2 = PI2/7,  ky2 = PI2/11;
  const Bx = 20 + 8*Math.sin(kx1*x)*Math.cos(ky1*y);
  const By =  0 + 6*Math.cos(kx2*x)*Math.sin(ky2*y);
  const Bz = 45 + 5*Math.sin(kx1*x+ky2*y) + 4*Math.cos(kx2*x+ky1*y);
  return { Bx, By, Bz, norm: Math.sqrt(Bx*Bx+By*By+Bz*Bz) };
}

// ─────────────────────────────────────────────────────────────
// TRAJECTORY  (Lemniscate of Bernoulli ≈ figure-8)
// ─────────────────────────────────────────────────────────────
const ROOM = 50;
function traj(t) {
  const s = 0.22, a = 14, cx = 25, cy = 25;
  const d = 1 + Math.sin(s*t)**2;
  return { x: cx + a*Math.cos(s*t)/d, y: cy + a*Math.sin(s*t)*Math.cos(s*t)/d };
}

// ─────────────────────────────────────────────────────────────
// RNG  (Box-Muller, cached spare)
// ─────────────────────────────────────────────────────────────
let _spare = null;
function randn(σ = 1) {
  if (_spare !== null) { const s = _spare; _spare = null; return s*σ; }
  let u, v, r;
  do { u = Math.random()*2-1; v = Math.random()*2-1; r = u*u+v*v; } while (r >= 1);
  const m = Math.sqrt(-2*Math.log(r)/r);
  _spare = v*m;
  return u*m*σ;
}

// ─────────────────────────────────────────────────────────────
// HEATMAP  (plasma colormap, precomputed at 180×180)
// ─────────────────────────────────────────────────────────────
const HM_RES = 180;
function buildHeatmap() {
  const norms = new Float32Array(HM_RES*HM_RES);
  let mn = 1e9, mx = -1e9;
  for (let iy = 0; iy < HM_RES; iy++)
    for (let ix = 0; ix < HM_RES; ix++) {
      const v = magField(ix/HM_RES*ROOM, iy/HM_RES*ROOM).norm;
      norms[iy*HM_RES+ix] = v;
      if (v < mn) mn = v; if (v > mx) mx = v;
    }
  const img = new ImageData(HM_RES, HM_RES);
  for (let i = 0; i < HM_RES*HM_RES; i++) {
    const t = (norms[i]-mn)/(mx-mn);
    // Plasma: deep purple → magenta → orange → yellow
    const r = Math.round(255*Math.min(1, 0.05 + t*(0.8 + t*(1.5 - t*1.2))));
    const g = Math.round(255*Math.min(1, Math.max(0, t*(1.8 - t*1.4))));
    const b = Math.round(255*Math.min(1, 0.55 + t*(-1.0 + t*0.8)));
    img.data[i*4]=r; img.data[i*4+1]=g; img.data[i*4+2]=b; img.data[i*4+3]=200;
  }
  return img;
}

// ─────────────────────────────────────────────────────────────
// QUATERNION → EULER
// ─────────────────────────────────────────────────────────────
function q2euler(w,x,y,z) {
  const R = 180/Math.PI;
  const sinp = 2*(w*y-z*x);
  return {
    roll:  Math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)) * R,
    pitch: Math.abs(sinp)>=1 ? Math.sign(sinp)*90 : Math.asin(sinp)*R,
    yaw:   Math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)) * R,
  };
}

// ─────────────────────────────────────────────────────────────
// UI ATOMS
// ─────────────────────────────────────────────────────────────
const LBL  = { fontFamily: C.font, fontSize: 10, color: C.txtSec, textTransform:"uppercase", letterSpacing:"0.1em" };
const MONO = { fontFamily: C.mono };
const CARD = { background: C.surface, borderRadius: 8, padding: "12px 14px" };
const PANEL= { background: C.panel, border:`1px solid ${C.border}`, borderRadius: 10 };

function StatusDot({ ok }) {
  const col = ok ? C.green : C.red;
  return <div style={{ width:7, height:7, borderRadius:"50%", background:col, boxShadow:`0 0 7px ${col}`, flexShrink:0 }} />;
}

function Badge({ label, ok }) {
  const col = ok ? C.green : C.red;
  return (
    <div style={{ display:"flex", alignItems:"center", gap:5 }}>
      <StatusDot ok={ok} />
      <span style={{ ...MONO, fontSize:10, color:col, letterSpacing:"0.07em" }}>{label}</span>
    </div>
  );
}

function MiniBar({ val, max, color, height=3 }) {
  return (
    <div style={{ height, background:C.lift, borderRadius:2, overflow:"hidden" }}>
      <div style={{ height:"100%", width:`${Math.min(100,Math.abs(val)/max*100)}%`, background:color, borderRadius:2, transition:"width 0.3s" }} />
    </div>
  );
}

function MetricTile({ label, value, unit, color=C.cyan, size=20 }) {
  return (
    <div style={CARD}>
      <div style={{ ...LBL, fontSize:9, marginBottom:5 }}>{label}</div>
      <div style={{ ...MONO, fontSize:size, color, fontWeight:600, lineHeight:1 }}>
        {value}<span style={{ fontSize:10, color:C.txtSec, marginLeft:3, fontWeight:400 }}>{unit}</span>
      </div>
    </div>
  );
}

function CustomTooltip({ active, payload, label }) {
  if (!active||!payload?.length) return null;
  return (
    <div style={{ background:C.panel, border:`1px solid ${C.border}`, borderRadius:5, padding:"6px 10px" }}>
      <div style={{ ...MONO, fontSize:10, color:C.txtSec, marginBottom:3 }}>t={label}s</div>
      {payload.map(p => (
        <div key={p.name} style={{ ...MONO, fontSize:11, color:p.color }}>{p.name}: {Number(p.value).toFixed(3)}</div>
      ))}
    </div>
  );
}

// ─────────────────────────────────────────────────────────────
// MAIN DASHBOARD
// ─────────────────────────────────────────────────────────────
const N_PF   = 200;
const HIST   = 150;
const MAP_PX = 460;

export default function MAINSDashboard() {
  const [tab, setTab] = useState("nav");

  // ── Simulation state ──────────────────────────────────────
  const [simT,    setSimT]    = useState(0);
  const [gt,      setGt]      = useState({ x:25, y:25 });
  const [est,     setEst]     = useState({ x:25, y:25 });
  const [traj_,   setTraj_]   = useState([{x:25,y:25}]);
  const [parts,   setParts]   = useState(() =>
    Array.from({length:N_PF}, () => ({x:25+randn(2),y:25+randn(2),w:1/N_PF}))
  );
  const [quat,    setQuat]    = useState({w:1,x:0,y:0,z:0});
  const [covHist, setCovHist] = useState([{t:"0.0", v:0.045}]);
  const [magHist, setMagHist] = useState([{t:"0.0", Bx:20, By:0, Bz:45}]);
  const [gradJ,   setGradJ]   = useState([[0.18,0.03,-0.05],[0.03,-0.12,0.08],[-0.05,0.08,-0.06]]);
  const [neff,    setNeff]    = useState(185);
  const [conf,    setConf]    = useState(0.82);
  const [lfMs,    setLfMs]    = useState(11.8);
  const [imuN,    setImuN]    = useState(0);
  const [pfN,     setPfN]     = useState(0);
  const [biases,  setBiases]  = useState({bgx:0.00012,bgy:-0.00008,bgz:0.00171,bax:0.00023,bay:-0.00041,baz:0.00009});
  const [ringFills,setRingFills]=useState({imu:0.12,mag:0.07,state:0.04,pose:0.02});

  // ── Canvas refs ───────────────────────────────────────────
  const mapRef  = useRef(null);
  const adiRef  = useRef(null);
  const hmRef   = useRef(null); // offscreen heatmap canvas

  // ── Precompute heatmap once ───────────────────────────────
  useEffect(() => {
    const font = document.createElement("link");
    font.rel = "stylesheet";
    font.href = "https://fonts.googleapis.com/css2?family=Syne:wght@400;600;700&family=JetBrains+Mono:wght@300;400;500&display=swap";
    document.head.appendChild(font);

    const oc = Object.assign(document.createElement("canvas"), {width:HM_RES,height:HM_RES});
    oc.getContext("2d").putImageData(buildHeatmap(), 0, 0);
    hmRef.current = oc;
  }, []);

  // ── 20 Hz simulation tick ─────────────────────────────────
  useEffect(() => {
    const id = setInterval(() => {
      setSimT(prev => {
        const nt = prev + 0.05;
        const ng = traj(nt);
        const ne = { x: ng.x + randn(0.06), y: ng.y + randn(0.06) };

        setGt(ng);
        setEst(ne);

        // Particles: predict + weight by field match
        setParts(pp => {
          const meas = magField(ne.x, ne.y);
          const σ = 1.0;
          let wSum = 0;
          const moved = pp.map(p => {
            const nx = p.x + (ne.x - p.x)*0.07 + randn(0.18);
            const ny = p.y + (ne.y - p.y)*0.07 + randn(0.18);
            const pf = magField(nx, ny);
            const d2 = (meas.Bx-pf.Bx)**2+(meas.By-pf.By)**2+(meas.Bz-pf.Bz)**2;
            const w = Math.exp(-d2/(2*σ*σ));
            wSum += w;
            return {x:nx,y:ny,w};
          });
          const inv = wSum > 1e-12 ? 1/wSum : 1/N_PF;
          return moved.map(p => ({...p, w: p.w*inv}));
        });

        // Trajectory history
        setTraj_(tr => {
          const n = [...tr, {x:ng.x,y:ng.y}];
          return n.length > HIST ? n.slice(-HIST) : n;
        });

        // EKF quaternion drift (slow yaw rotation)
        setQuat(q => {
          const δz = 0.22*0.05;
          const nw = q.w - 0.5*q.z*δz + randn(0.0002);
          const nx_ = q.x + randn(0.0002);
          const ny_ = q.y + randn(0.0002);
          const nz_ = q.z + 0.5*q.w*δz + randn(0.0002);
          const nm = Math.sqrt(nw*nw+nx_*nx_+ny_*ny_+nz_*nz_);
          return {w:nw/nm,x:nx_/nm,y:ny_/nm,z:nz_/nm};
        });

        // Covariance trace (slow decay with noise)
        setCovHist(h => {
          const last = h.length ? h[h.length-1].v : 0.045;
          const nv = Math.max(0.0005, Math.min(0.12, last*0.993 + 0.0004 + Math.abs(randn(0.0003))));
          const n = [...h, {t:nt.toFixed(1), v:nv}];
          return n.length > 100 ? n.slice(-100) : n;
        });

        // Magnetic field history
        setMagHist(h => {
          const {Bx,By,Bz} = magField(ng.x, ng.y);
          const n = [...h, {t:nt.toFixed(1), Bx:Bx+randn(0.08), By:By+randn(0.08), Bz:Bz+randn(0.08)}];
          return n.length > 100 ? n.slice(-100) : n;
        });

        // Gradient tensor (evolve slowly)
        setGradJ(J => J.map((row,ri) =>
          row.map((v,ci) => {
            const base = v + randn(0.003);
            // Enforce traceless: J[2][2] = -(J[0][0]+J[1][1])
            return (ri===2&&ci===2) ? -(J[0][0]+J[1][1]) : base;
          })
        ));

        // Particle filter stats
        const newNeff = Math.max(60, Math.min(197, neff + randn(2.5)));
        setNeff(newNeff);
        setConf(Math.max(0.25, Math.min(0.97, conf + randn(0.015))));
        setLfMs(Math.max(4, Math.min(28, lfMs + randn(0.4))));
        setImuN(n => n + 10);
        setPfN(n => n + 1);
        setBiases(b => ({
          bgx:b.bgx+randn(5e-7), bgy:b.bgy+randn(5e-7), bgz:b.bgz+randn(5e-7),
          bax:b.bax+randn(3e-6), bay:b.bay+randn(3e-6), baz:b.baz+randn(3e-6),
        }));
        setRingFills(r => ({
          imu:   Math.max(0.01, Math.min(0.55, r.imu   + randn(0.02))),
          mag:   Math.max(0.01, Math.min(0.45, r.mag   + randn(0.015))),
          state: Math.max(0.01, Math.min(0.35, r.state + randn(0.01))),
          pose:  Math.max(0.01, Math.min(0.25, r.pose  + randn(0.008))),
        }));
        return nt;
      });
    }, 50);
    return () => clearInterval(id);
  }, []);  // eslint-disable-line

  // ── Draw navigation map ───────────────────────────────────
  useEffect(() => {
    if (tab !== "nav" || !mapRef.current || !hmRef.current) return;
    const canvas = mapRef.current;
    const ctx = canvas.getContext("2d");
    const W = MAP_PX, H = MAP_PX, sc = W/ROOM;

    ctx.clearRect(0,0,W,H);

    // Heatmap
    ctx.drawImage(hmRef.current, 0, 0, W, H);

    // Vignette overlay
    const vig = ctx.createRadialGradient(W/2,H/2,W*0.2, W/2,H/2,W*0.75);
    vig.addColorStop(0, "rgba(6,8,16,0)");
    vig.addColorStop(1, "rgba(6,8,16,0.6)");
    ctx.fillStyle = vig;
    ctx.fillRect(0,0,W,H);

    // Grid
    ctx.lineWidth = 0.5;
    ctx.strokeStyle = "rgba(40,180,255,0.07)";
    for (let i = 0; i <= ROOM; i += 5) {
      const p = i*sc;
      ctx.beginPath(); ctx.moveTo(p,0); ctx.lineTo(p,H); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(0,p); ctx.lineTo(W,p); ctx.stroke();
    }
    // Scale ticks
    ctx.fillStyle = "rgba(40,180,255,0.3)";
    ctx.font = `8px JetBrains Mono`;
    for (let i = 0; i <= ROOM; i += 10) {
      ctx.fillText(`${i}m`, i*sc+2, H-2);
    }

    // Trajectory (fading line)
    if (traj_.length > 1) {
      for (let i = 1; i < traj_.length; i++) {
        const alpha = (i/traj_.length)*0.7;
        ctx.beginPath();
        ctx.moveTo(traj_[i-1].x*sc, traj_[i-1].y*sc);
        ctx.lineTo(traj_[i].x*sc, traj_[i].y*sc);
        ctx.strokeStyle = `rgba(40,180,255,${alpha})`;
        ctx.lineWidth = 1.5;
        ctx.stroke();
      }
    }

    // Particles
    parts.forEach(p => {
      const α = Math.min(0.85, p.w*N_PF*0.6 + 0.1);
      const r = Math.max(1, Math.min(3.5, p.w*N_PF*2));
      ctx.beginPath();
      ctx.arc(p.x*sc, p.y*sc, r, 0, PI2);
      ctx.fillStyle = `rgba(0,232,150,${α})`;
      ctx.fill();
    });

    // Ground truth (amber dot)
    ctx.beginPath();
    ctx.arc(gt.x*sc, gt.y*sc, 4, 0, PI2);
    ctx.fillStyle = "rgba(255,176,32,0.7)";
    ctx.fill();

    // Estimated position — glowing reticle
    const ex = est.x*sc, ey = est.y*sc;
    const grd = ctx.createRadialGradient(ex,ey,0, ex,ey,22);
    grd.addColorStop(0, "rgba(40,180,255,0.4)");
    grd.addColorStop(1, "rgba(40,180,255,0)");
    ctx.fillStyle = grd;
    ctx.beginPath(); ctx.arc(ex,ey,22,0,PI2); ctx.fill();

    ctx.strokeStyle = C.cyan; ctx.lineWidth = 1.5;
    [[ex-14,ey,ex-4,ey],[ex+4,ey,ex+14,ey],[ex,ey-14,ex,ey-4],[ex,ey+4,ex,ey+14]].forEach(([x0,y0,x1,y1]) => {
      ctx.beginPath(); ctx.moveTo(x0,y0); ctx.lineTo(x1,y1); ctx.stroke();
    });
    ctx.beginPath(); ctx.arc(ex,ey,5,0,PI2); ctx.stroke();
    ctx.beginPath(); ctx.arc(ex,ey,2,0,PI2); ctx.fillStyle=C.cyan; ctx.fill();

    // Frame border
    ctx.strokeStyle = "rgba(40,180,255,0.25)"; ctx.lineWidth = 1.5;
    ctx.strokeRect(1,1,W-2,H-2);
    // Corner marks
    const cs = 14;
    [[0,0],[W,0],[0,H],[W,H]].forEach(([cx_,cy_]) => {
      const sx = cx_ === 0 ? 1 : W-cs-1;
      const sy = cy_ === 0 ? 1 : H-cs-1;
      ctx.strokeStyle="rgba(40,180,255,0.5)"; ctx.lineWidth=1.5;
      ctx.beginPath();
      ctx.moveTo(sx, cy_===0?sy+cs:sy); ctx.lineTo(sx, sy);
      ctx.lineTo(cx_===0?sx+cs:sx-cs+sx, sy); // simplified
      ctx.stroke();
    });
  }, [tab, gt, est, parts, traj_]);

  // ── Draw ADI ──────────────────────────────────────────────
  useEffect(() => {
    if (tab !== "attitude" || !adiRef.current) return;
    const canvas = adiRef.current;
    const ctx = canvas.getContext("2d");
    const W = 240, H = 240, cx = W/2, cy = H/2, R = 110;
    const { roll, pitch } = q2euler(quat.w,quat.x,quat.y,quat.z);

    ctx.clearRect(0,0,W,H);
    ctx.save();
    ctx.beginPath(); ctx.arc(cx,cy,R,0,PI2); ctx.clip();

    // Roll frame
    ctx.save();
    ctx.translate(cx,cy); ctx.rotate(roll*Math.PI/180); ctx.translate(-cx,-cy);

    const hy = cy + pitch*(R/45);

    // Sky
    const sky = ctx.createLinearGradient(0,0,0,hy);
    sky.addColorStop(0,"#061428"); sky.addColorStop(1,"#0d2840");
    ctx.fillStyle=sky; ctx.fillRect(0,0,W,hy+R+10);

    // Ground
    const gnd = ctx.createLinearGradient(0,hy,0,H);
    gnd.addColorStop(0,"#2a1000"); gnd.addColorStop(1,"#3e1800");
    ctx.fillStyle=gnd; ctx.fillRect(0,hy,W,H-hy+R+10);

    // Horizon
    ctx.strokeStyle="#fff"; ctx.lineWidth=2;
    ctx.beginPath(); ctx.moveTo(0,hy); ctx.lineTo(W,hy); ctx.stroke();
    // Horizon end-bars
    ctx.lineWidth=3;
    [[cx-R*0.65,cx-R*0.35],[cx+R*0.35,cx+R*0.65]].forEach(([a,b])=>{
      ctx.beginPath(); ctx.moveTo(a,hy); ctx.lineTo(b,hy); ctx.stroke();
    });

    // Pitch ladder
    ctx.strokeStyle="rgba(255,255,255,0.55)"; ctx.fillStyle="rgba(255,255,255,0.55)";
    ctx.font="9px JetBrains Mono"; ctx.textAlign="center";
    for (let pd=-30; pd<=30; pd+=10) {
      if (pd===0) continue;
      const ly = hy - pd*(R/45);
      const len = Math.abs(pd)===20 ? R*0.42 : R*0.28;
      ctx.lineWidth=1;
      ctx.beginPath(); ctx.moveTo(cx-len,ly); ctx.lineTo(cx+len,ly); ctx.stroke();
      ctx.fillText(Math.abs(pd)+"°", cx-len-16, ly+3);
      ctx.fillText(Math.abs(pd)+"°", cx+len+16, ly+3);
    }
    ctx.restore(); // unroll

    // Roll arc
    const aR = R-10;
    ctx.strokeStyle="rgba(40,180,255,0.4)"; ctx.lineWidth=1;
    ctx.beginPath(); ctx.arc(cx,cy,aR,-Math.PI*0.77,-Math.PI*0.23); ctx.stroke();
    // Roll tick marks
    [-30,-20,-10,0,10,20,30].forEach(a => {
      const ar = (a-90)*Math.PI/180;
      const inner = aR-5, outer = aR+2;
      ctx.strokeStyle=a===0?"rgba(40,180,255,0.8)":"rgba(40,180,255,0.35)";
      ctx.lineWidth=a===0?1.5:1;
      ctx.beginPath();
      ctx.moveTo(cx+Math.cos(ar)*inner, cy+Math.sin(ar)*inner);
      ctx.lineTo(cx+Math.cos(ar)*outer, cy+Math.sin(ar)*outer);
      ctx.stroke();
    });
    // Roll pointer
    ctx.save();
    ctx.translate(cx,cy); ctx.rotate(roll*Math.PI/180);
    ctx.fillStyle=C.cyan;
    ctx.beginPath(); ctx.moveTo(0,-(aR+3)); ctx.lineTo(-5,-(aR-10)); ctx.lineTo(5,-(aR-10)); ctx.closePath(); ctx.fill();
    ctx.restore();

    // Airplane symbol
    ctx.strokeStyle=C.cyan; ctx.lineWidth=2.5;
    [[cx-R*0.38,cy,cx-R*0.12,cy],[cx+R*0.12,cy,cx+R*0.38,cy]].forEach(([x0,y0,x1,y1])=>{
      ctx.beginPath(); ctx.moveTo(x0,y0); ctx.lineTo(x1,y1); ctx.stroke();
    });
    ctx.beginPath(); ctx.moveTo(cx,cy-7); ctx.lineTo(cx,cy+7); ctx.stroke();
    ctx.beginPath(); ctx.arc(cx,cy,4,0,PI2); ctx.stroke();

    ctx.restore(); // unclip

    // Outer ring
    ctx.beginPath(); ctx.arc(cx,cy,R,0,PI2);
    ctx.strokeStyle="rgba(40,180,255,0.35)"; ctx.lineWidth=2; ctx.stroke();

    // Cardinal labels
    ctx.fillStyle="rgba(40,180,255,0.5)"; ctx.font="9px Syne"; ctx.textAlign="center";
    ctx.fillText("N",cx,cy-R+14); ctx.fillText("S",cx,cy+R-4);
    ctx.fillText("W",cx-R+8,cy+4); ctx.fillText("E",cx+R-8,cy+4);
  }, [tab, quat]);

  // ── Render helpers ────────────────────────────────────────
  const euler   = q2euler(quat.w, quat.x, quat.y, quat.z);
  const magNow  = magField(est.x, est.y);
  const covLast = covHist.length ? covHist[covHist.length-1].v : 0.045;

  const TABS = [
    { id:"nav",      sym:"⊕", label:"NAVIGATION" },
    { id:"attitude", sym:"◈", label:"ATTITUDE"   },
    { id:"magnetic", sym:"∿", label:"MAGNETIC"   },
    { id:"system",   sym:"⏻", label:"SYSTEM"     },
  ];

  return (
    <div style={{ display:"flex", flexDirection:"column", height:"100vh", background:C.bg, fontFamily:C.font, color:C.txtPri, overflow:"hidden" }}>

      {/* ──────────── HEADER ──────────── */}
      <header style={{ display:"flex", alignItems:"center", padding:"0 20px", height:50, background:C.panel, borderBottom:`1px solid ${C.border}`, flexShrink:0, gap:16 }}>
        {/* Logo */}
        <div style={{ display:"flex", alignItems:"center", gap:9 }}>
          <div style={{ width:30, height:30, borderRadius:7, background:"linear-gradient(135deg,#28b4ff,#0050cc)", display:"flex", alignItems:"center", justifyContent:"center" }}>
            <svg width="18" height="18" viewBox="0 0 18 18" fill="none">
              <circle cx="9" cy="9" r="3.5" fill="white"/>
              <path d="M9 1v2.5M9 14.5V17M1 9h2.5M14.5 9H17" stroke="white" strokeWidth="1.8" strokeLinecap="round"/>
              <circle cx="9" cy="9" r="7" stroke="white" strokeWidth="0.8" opacity="0.4"/>
            </svg>
          </div>
          <div>
            <div style={{ fontSize:14, fontWeight:700, letterSpacing:"0.18em", color:C.txtPri, lineHeight:1 }}>MAINS</div>
            <div style={{ fontSize:9, color:C.txtSec, letterSpacing:"0.08em" }}>MAGNETO-INERTIAL POSITIONING</div>
          </div>
        </div>

        <div style={{ width:1, height:28, background:C.border }} />

        {[{l:"EKF",ok:true},{l:"PF",ok:true},{l:"GPR",ok:true},{l:"LF",ok:lfMs<22}].map(({l,ok})=>(
          <Badge key={l} label={l} ok={ok} />
        ))}

        <div style={{ flex:1 }} />
        <span style={{ ...MONO, fontSize:11, color:C.txtSec }}>t = {simT.toFixed(1)} s</span>
        <div style={{ width:1, height:20, background:C.border }} />
        <span style={{ ...MONO, fontSize:11, color:C.txtSec }}>IMU #{imuN.toLocaleString()}</span>
        <div style={{ width:1, height:20, background:C.border }} />
        <div style={{ display:"flex", alignItems:"center", gap:5 }}>
          <div style={{ width:6, height:6, borderRadius:"50%", background:C.green, animation:"pulse 2s infinite", boxShadow:`0 0 8px ${C.green}` }} />
          <span style={{ ...MONO, fontSize:10, color:C.green }}>LIVE</span>
        </div>
      </header>

      {/* ──────────── BODY ──────────── */}
      <div style={{ display:"flex", flex:1, overflow:"hidden" }}>

        {/* ── SIDEBAR ── */}
        <nav style={{ width:172, background:C.panel, borderRight:`1px solid ${C.border}`, flexShrink:0, display:"flex", flexDirection:"column" }}>
          <div style={{ flex:1, paddingTop:8 }}>
            {TABS.map(({id,sym,label})=>(
              <button key={id} onClick={()=>setTab(id)} style={{
                display:"flex", alignItems:"center", gap:10, width:"100%",
                padding:"11px 16px", border:"none", cursor:"pointer",
                background: tab===id ? C.surface : "transparent",
                color: tab===id ? C.cyan : C.txtSec,
                borderLeft:`2px solid ${tab===id?C.cyan:"transparent"}`,
                fontFamily:C.font, fontSize:11, letterSpacing:"0.09em",
                textAlign:"left", transition:"all 0.15s"
              }}>
                <span style={{ fontSize:16 }}>{sym}</span>{label}
              </button>
            ))}
          </div>

          {/* Sidebar mini-stats */}
          <div style={{ padding:"12px 14px", borderTop:`1px solid ${C.border}` }}>
            <div style={{ ...LBL, fontSize:9, marginBottom:8 }}>QUICK STATS</div>
            {[
              {l:"CONF",  v:`${(conf*100).toFixed(0)}%`,   c: conf>0.6?C.green:C.amber },
              {l:"NEFF",  v:`${Math.round(neff)}/200`,     c: neff>100?C.cyan:C.amber  },
              {l:"LF",    v:`${lfMs.toFixed(1)}ms`,        c: lfMs<18?C.green:C.amber  },
              {l:"|B|",   v:`${magNow.norm.toFixed(1)}μT`, c: C.txtPri                 },
            ].map(({l,v,c})=>(
              <div key={l} style={{ display:"flex", justifyContent:"space-between", alignItems:"center", marginBottom:6 }}>
                <span style={{ ...LBL, fontSize:9 }}>{l}</span>
                <span style={{ ...MONO, fontSize:11, color:c }}>{v}</span>
              </div>
            ))}
          </div>
        </nav>

        {/* ──────────── MAIN CONTENT ──────────── */}
        <main style={{ flex:1, overflow:"auto", padding:14 }}>

          {/* ════════ NAVIGATION TAB ════════ */}
          {tab==="nav" && (
            <div style={{ display:"grid", gridTemplateColumns:`${MAP_PX}px 1fr`, gap:14, alignItems:"start" }}>

              {/* Map canvas */}
              <div style={{ ...PANEL, padding:6, position:"relative" }}>
                <canvas ref={mapRef} width={MAP_PX} height={MAP_PX} style={{ display:"block" }} />
                {/* Compass rose top-right */}
                <div style={{ position:"absolute", top:14, right:14, width:40, height:40, opacity:0.5 }}>
                  <svg viewBox="0 0 40 40" fill="none">
                    <circle cx="20" cy="20" r="18" stroke={C.cyan} strokeWidth="0.6" opacity="0.4"/>
                    <polygon points="20,4 22,20 20,24 18,20" fill={C.cyan} opacity="0.9"/>
                    <polygon points="20,36 22,20 20,16 18,20" fill={C.txtSec} opacity="0.6"/>
                    <text x="20" y="3" fill={C.cyan} fontSize="7" textAnchor="middle" fontFamily="Syne">N</text>
                  </svg>
                </div>
                {/* Legend */}
                <div style={{ position:"absolute", bottom:12, left:12, display:"flex", flexDirection:"column", gap:5 }}>
                  {[
                    {c:C.cyan,            l:"Position estimate"},
                    {c:"rgba(255,176,32,0.8)",l:"Ground truth"},
                    {c:"rgba(0,232,150,0.7)", l:"Particle cloud"},
                  ].map(({c,l})=>(
                    <div key={l} style={{ display:"flex", alignItems:"center", gap:6 }}>
                      <div style={{ width:7, height:7, borderRadius:"50%", background:c, flexShrink:0 }} />
                      <span style={{ ...LBL, fontSize:9 }}>{l}</span>
                    </div>
                  ))}
                </div>
              </div>

              {/* Right metrics column */}
              <div style={{ display:"flex", flexDirection:"column", gap:10 }}>

                {/* Position */}
                <div style={{ ...PANEL, padding:14 }}>
                  <div style={{ ...LBL, marginBottom:12 }}>POSITION ESTIMATE  (NED)</div>
                  <div style={{ display:"grid", gridTemplateColumns:"1fr 1fr 1fr", gap:8, marginBottom:12 }}>
                    {[
                      {a:"N (X)", v:est.x, c:C.cyan },
                      {a:"E (Y)", v:est.y, c:C.green},
                      {a:"D (Z)", v:0,     c:C.amber},
                    ].map(({a,v,c})=>(
                      <div key={a} style={{ background:C.surface, borderRadius:7, padding:"10px 10px" }}>
                        <div style={{ ...LBL, fontSize:9, marginBottom:4 }}>{a}</div>
                        <div style={{ ...MONO, fontSize:17, color:c, fontWeight:600 }}>
                          {v.toFixed(2)}<span style={{ fontSize:10, color:C.txtSec, marginLeft:2 }}>m</span>
                        </div>
                      </div>
                    ))}
                  </div>
                  {/* Confidence */}
                  <div>
                    <div style={{ display:"flex", justifyContent:"space-between", marginBottom:5 }}>
                      <span style={{ ...LBL, fontSize:9 }}>CONFIDENCE</span>
                      <span style={{ ...MONO, fontSize:11, color: conf>0.7?C.green:C.amber }}>{(conf*100).toFixed(1)}%</span>
                    </div>
                    <div style={{ height:5, background:C.surface, borderRadius:3, overflow:"hidden" }}>
                      <div style={{ height:"100%", width:`${conf*100}%`, background:`linear-gradient(90deg,${C.cyan},${C.green})`, borderRadius:3, transition:"width 0.35s" }} />
                    </div>
                  </div>
                </div>

                {/* Particle filter */}
                <div style={{ ...PANEL, padding:14 }}>
                  <div style={{ ...LBL, marginBottom:10 }}>PARTICLE FILTER / MCL</div>
                  <div style={{ display:"grid", gridTemplateColumns:"1fr 1fr", gap:8 }}>
                    {[
                      {l:"N particles", v:N_PF,             c:C.txtPri},
                      {l:"Neff",        v:Math.round(neff),  c:neff>100?C.green:C.amber},
                      {l:"Efficiency",  v:`${(neff/N_PF*100).toFixed(0)}%`, c:C.cyan},
                      {l:"PF updates",  v:pfN,              c:C.txtPri},
                    ].map(({l,v,c})=>(
                      <div key={l} style={{ background:C.surface, borderRadius:6, padding:"8px 10px" }}>
                        <div style={{ ...LBL, fontSize:9, marginBottom:3 }}>{l}</div>
                        <div style={{ ...MONO, fontSize:14, color:c }}>{v}</div>
                      </div>
                    ))}
                  </div>
                </div>

                {/* Magnetometer now */}
                <div style={{ ...PANEL, padding:14 }}>
                  <div style={{ ...LBL, marginBottom:10 }}>MAGNETOMETER  (μT)</div>
                  {[
                    {l:"Bx (N)", v:magNow.Bx, c:"#ff6688", mx:35},
                    {l:"By (E)", v:magNow.By, c:C.green,    mx:12},
                    {l:"Bz (D)", v:magNow.Bz, c:C.cyan,     mx:60},
                    {l:"|B|",    v:magNow.norm,c:C.amber,   mx:70},
                  ].map(({l,v,c,mx})=>(
                    <div key={l} style={{ marginBottom:9 }}>
                      <div style={{ display:"flex", justifyContent:"space-between", marginBottom:3 }}>
                        <span style={{ ...MONO, fontSize:10, color:c }}>{l}</span>
                        <span style={{ ...MONO, fontSize:10, color:C.txtSec }}>{v.toFixed(2)}</span>
                      </div>
                      <MiniBar val={v} max={mx} color={c} height={3} />
                    </div>
                  ))}
                </div>

                {/* EKF attitude summary */}
                <div style={{ ...PANEL, padding:14 }}>
                  <div style={{ ...LBL, marginBottom:10 }}>EKF ATTITUDE SUMMARY</div>
                  {[
                    {l:"Roll",  v:euler.roll,  c:"#ff6688"},
                    {l:"Pitch", v:euler.pitch, c:C.green},
                    {l:"Yaw",   v:euler.yaw,   c:C.cyan},
                  ].map(({l,v,c})=>(
                    <div key={l} style={{ display:"flex", justifyContent:"space-between", marginBottom:7 }}>
                      <span style={{ ...LBL, fontSize:9, minWidth:36 }}>{l}</span>
                      <div style={{ flex:1, margin:"0 10px" }}>
                        <MiniBar val={Math.abs(v)} max={180} color={c} height={2} />
                      </div>
                      <span style={{ ...MONO, fontSize:11, color:c }}>{v.toFixed(1)}°</span>
                    </div>
                  ))}
                </div>
              </div>
            </div>
          )}

          {/* ════════ ATTITUDE TAB ════════ */}
          {tab==="attitude" && (
            <div style={{ display:"grid", gridTemplateColumns:"auto 1fr", gap:14, alignItems:"start" }}>
              {/* Left: ADI + angles */}
              <div style={{ display:"flex", flexDirection:"column", gap:12 }}>
                <div style={{ ...PANEL, padding:12 }}>
                  <div style={{ ...LBL, marginBottom:8 }}>ATTITUDE DIRECTION INDICATOR</div>
                  <canvas ref={adiRef} width={240} height={240} style={{ display:"block" }} />
                </div>

                <div style={{ ...PANEL, padding:14 }}>
                  <div style={{ ...LBL, marginBottom:10 }}>EULER ANGLES</div>
                  {[
                    {n:"Roll",  v:euler.roll,  c:"#ff6688", rng:180},
                    {n:"Pitch", v:euler.pitch, c:C.green,   rng:90},
                    {n:"Yaw",   v:euler.yaw,   c:C.cyan,    rng:180},
                  ].map(({n,v,c,rng})=>(
                    <div key={n} style={{ marginBottom:11 }}>
                      <div style={{ display:"flex", justifyContent:"space-between", marginBottom:4 }}>
                        <span style={{ ...LBL, fontSize:9 }}>{n}</span>
                        <span style={{ ...MONO, fontSize:12, color:c }}>{v.toFixed(3)}°</span>
                      </div>
                      {/* Bidirectional bar */}
                      <div style={{ height:4, background:C.surface, borderRadius:2, position:"relative" }}>
                        <div style={{
                          position:"absolute", top:0, height:"100%",
                          left: v<0 ? `${50+v/rng*50}%` : "50%",
                          width:`${Math.abs(v)/rng*50}%`,
                          background:c, borderRadius:2
                        }} />
                        <div style={{ position:"absolute", top:-1, left:"50%", width:1, height:6, background:C.txtSec, transform:"translateX(-50%)" }} />
                      </div>
                    </div>
                  ))}
                </div>
              </div>

              {/* Right: quaternion + cov + biases */}
              <div style={{ display:"flex", flexDirection:"column", gap:12 }}>

                <div style={{ ...PANEL, padding:14 }}>
                  <div style={{ ...LBL, marginBottom:10 }}>ORIENTATION QUATERNION  q ∈ S³</div>
                  <div style={{ display:"grid", gridTemplateColumns:"repeat(4,1fr)", gap:8 }}>
                    {[
                      {l:"qw", v:quat.w, c:C.txtPri},
                      {l:"qx", v:quat.x, c:"#ff6688"},
                      {l:"qy", v:quat.y, c:C.green},
                      {l:"qz", v:quat.z, c:C.cyan},
                    ].map(({l,v,c})=>(
                      <div key={l} style={{ background:C.surface, borderRadius:7, padding:"10px 8px", textAlign:"center" }}>
                        <div style={{ ...LBL, fontSize:9, marginBottom:4 }}>{l}</div>
                        <div style={{ ...MONO, fontSize:13, color:c }}>{v.toFixed(5)}</div>
                      </div>
                    ))}
                  </div>
                  <div style={{ marginTop:10, display:"flex", justifyContent:"space-between" }}>
                    <span style={{ ...LBL, fontSize:9 }}>‖q‖₂</span>
                    <span style={{ ...MONO, fontSize:11, color:C.green }}>
                      {Math.sqrt(quat.w**2+quat.x**2+quat.y**2+quat.z**2).toFixed(8)}
                    </span>
                  </div>
                </div>

                {/* Covariance trace */}
                <div style={{ ...PANEL, padding:14 }}>
                  <div style={{ display:"flex", justifyContent:"space-between", alignItems:"center", marginBottom:10 }}>
                    <span style={{ ...LBL }}>ERROR-STATE COVARIANCE  tr(P) ∈ ℝ⁹ˣ⁹</span>
                    <span style={{ ...MONO, fontSize:11, color:C.cyan }}>{covLast.toFixed(5)}</span>
                  </div>
                  <ResponsiveContainer width="100%" height={160}>
                    <AreaChart data={covHist}>
                      <defs>
                        <linearGradient id="covG" x1="0" y1="0" x2="0" y2="1">
                          <stop offset="5%" stopColor={C.cyan} stopOpacity={0.25}/>
                          <stop offset="95%" stopColor={C.cyan} stopOpacity={0}/>
                        </linearGradient>
                      </defs>
                      <XAxis dataKey="t" tick={{fill:C.txtSec,fontSize:9,fontFamily:C.mono}} tickLine={false} axisLine={false} interval="preserveStartEnd"/>
                      <YAxis tick={{fill:C.txtSec,fontSize:9,fontFamily:C.mono}} tickLine={false} axisLine={false} width={46}/>
                      <Tooltip content={<CustomTooltip/>}/>
                      <Area type="monotone" dataKey="v" stroke={C.cyan} fill="url(#covG)" strokeWidth={1.5} dot={false} name="tr(P)"/>
                    </AreaChart>
                  </ResponsiveContainer>
                </div>

                {/* Biases */}
                <div style={{ ...PANEL, padding:14 }}>
                  <div style={{ ...LBL, marginBottom:10 }}>SENSOR BIAS ESTIMATES</div>
                  <div style={{ display:"grid", gridTemplateColumns:"1fr 1fr", gap:12 }}>
                    <div>
                      <div style={{ ...LBL, fontSize:9, color:C.amber, marginBottom:7 }}>GYRO BIAS  (rad/s)</div>
                      {["x","y","z"].map(a=>(
                        <div key={a} style={{ display:"flex", justifyContent:"space-between", marginBottom:5 }}>
                          <span style={{ ...MONO, fontSize:10, color:C.txtSec }}>b_g{a}</span>
                          <span style={{ ...MONO, fontSize:11, color:C.amber }}>{biases[`bg${a}`].toFixed(6)}</span>
                        </div>
                      ))}
                    </div>
                    <div>
                      <div style={{ ...LBL, fontSize:9, color:"#ff6688", marginBottom:7 }}>ACCEL BIAS  (m/s²)</div>
                      {["x","y","z"].map(a=>(
                        <div key={a} style={{ display:"flex", justifyContent:"space-between", marginBottom:5 }}>
                          <span style={{ ...MONO, fontSize:10, color:C.txtSec }}>b_a{a}</span>
                          <span style={{ ...MONO, fontSize:11, color:"#ff6688" }}>{biases[`ba${a}`].toFixed(6)}</span>
                        </div>
                      ))}
                    </div>
                  </div>
                </div>
              </div>
            </div>
          )}

          {/* ════════ MAGNETIC TAB ════════ */}
          {tab==="magnetic" && (
            <div style={{ display:"flex", flexDirection:"column", gap:14 }}>

              {/* Field time series + gradient tensor */}
              <div style={{ display:"grid", gridTemplateColumns:"1fr auto", gap:14 }}>
                <div style={{ ...PANEL, padding:14 }}>
                  <div style={{ ...LBL, marginBottom:10 }}>MAGNETIC FIELD TIME SERIES  (μT)</div>
                  <ResponsiveContainer width="100%" height={220}>
                    <LineChart data={magHist}>
                      <XAxis dataKey="t" tick={{fill:C.txtSec,fontSize:9,fontFamily:C.mono}} tickLine={false} axisLine={false} interval="preserveStartEnd"/>
                      <YAxis tick={{fill:C.txtSec,fontSize:9,fontFamily:C.mono}} tickLine={false} axisLine={false} domain={["auto","auto"]} width={40}/>
                      <Tooltip content={<CustomTooltip/>}/>
                      <Legend wrapperStyle={{fontFamily:C.mono,fontSize:10}} />
                      <Line type="monotone" dataKey="Bx" stroke="#ff6688" strokeWidth={1.5} dot={false} name="Bx"/>
                      <Line type="monotone" dataKey="By" stroke={C.green}  strokeWidth={1.5} dot={false} name="By"/>
                      <Line type="monotone" dataKey="Bz" stroke={C.cyan}   strokeWidth={1.5} dot={false} name="Bz"/>
                    </LineChart>
                  </ResponsiveContainer>
                </div>

                {/* Gradient tensor */}
                <div style={{ ...PANEL, padding:14, minWidth:280 }}>
                  <div style={{ ...LBL, marginBottom:4 }}>SPATIAL GRADIENT  J_M ∈ ℝ³ˣ³</div>
                  <div style={{ fontSize:10, color:C.txtSec, fontFamily:C.mono, marginBottom:10 }}>
                    ∇·M = 0  ·  ∇×M = 0  →  sym · traceless
                  </div>
                  {/* Matrix display */}
                  <div style={{ display:"flex", gap:8, alignItems:"stretch", marginBottom:10 }}>
                    {/* Left bracket */}
                    <div style={{ display:"flex", flexDirection:"column", justifyContent:"space-between", opacity:0.4, color:C.cyan, fontSize:30, lineHeight:1, padding:"2px 0" }}>
                      <span>⎡</span><span>⎢</span><span>⎣</span>
                    </div>
                    <div style={{ display:"grid", gridTemplateColumns:"repeat(3,1fr)", gap:4, flex:1 }}>
                      {gradJ.flatMap((row,ri)=>row.map((v,ci)=>{
                        const isDiag = ri===ci;
                        const isFixed = ri===2&&ci===2;
                        return (
                          <div key={`${ri}${ci}`} style={{
                            background: isDiag ? "rgba(40,180,255,0.08)" : C.surface,
                            border: `1px solid ${isDiag?"rgba(40,180,255,0.22)":"transparent"}`,
                            borderRadius:5, padding:"7px 6px", textAlign:"center"
                          }}>
                            <div style={{ ...LBL, fontSize:8, marginBottom:3 }}>
                              {["Mx","My","Mz"][ri]}/{["x","y","z"][ci]}
                            </div>
                            <div style={{ ...MONO, fontSize:12, color: isFixed?C.amber:(Math.abs(v)>0.18?"#ff6688":C.cyan) }}>
                              {v.toFixed(4)}
                            </div>
                          </div>
                        );
                      }))}
                    </div>
                    <div style={{ display:"flex", flexDirection:"column", justifyContent:"space-between", opacity:0.4, color:C.cyan, fontSize:30, lineHeight:1, padding:"2px 0" }}>
                      <span>⎤</span><span>⎥</span><span>⎦</span>
                    </div>
                  </div>
                  <div style={{ fontSize:10, color:C.txtSec, fontFamily:C.mono, padding:"7px 8px", background:C.surface, borderRadius:5 }}>
                    J[2,2] = −(J[0,0]+J[1,1]) = <span style={{ color:C.amber }}>{(-(gradJ[0][0]+gradJ[1][1])).toFixed(4)}</span>
                  </div>
                </div>
              </div>

              {/* Field components at current position */}
              <div style={{ ...PANEL, padding:14 }}>
                <div style={{ ...LBL, marginBottom:12 }}>FIELD VECTOR AT ESTIMATED POSITION  ({est.x.toFixed(1)}, {est.y.toFixed(1)}, 0.0) m</div>
                <div style={{ display:"grid", gridTemplateColumns:"repeat(4,1fr)", gap:12 }}>
                  {[
                    {n:"NORTH  Bx", v:magNow.Bx, max:35, c:"#ff6688"},
                    {n:"EAST   By", v:magNow.By, max:12, c:C.green  },
                    {n:"DOWN   Bz", v:magNow.Bz, max:60, c:C.cyan   },
                    {n:"NORM  |B|", v:magNow.norm, max:70, c:C.amber},
                  ].map(({n,v,max,c})=>(
                    <div key={n} style={{ background:C.surface, borderRadius:8, padding:14 }}>
                      <div style={{ ...LBL, fontSize:9, marginBottom:8 }}>{n}</div>
                      <div style={{ ...MONO, fontSize:22, color:c, marginBottom:8, fontWeight:500 }}>
                        {v.toFixed(2)}<span style={{ fontSize:11, color:C.txtSec, marginLeft:4 }}>μT</span>
                      </div>
                      <MiniBar val={v} max={max} color={c} height={4} />
                    </div>
                  ))}
                </div>
              </div>

              {/* Velocity from magnetic odometry */}
              <div style={{ ...PANEL, padding:14 }}>
                <div style={{ ...LBL, marginBottom:12 }}>MAGNETIC ODOMETRY  v = J_M⁺ (Ṁ + ω×M)</div>
                <div style={{ display:"grid", gridTemplateColumns:"repeat(3,1fr)", gap:10 }}>
                  {(() => {
                    const vx = (gradJ[0][0]*randn(0.05)+gradJ[0][1]*randn(0.04)) + randn(0.03);
                    const vy = (gradJ[1][0]*randn(0.05)+gradJ[1][1]*randn(0.04)) + randn(0.03);
                    const vz = randn(0.02);
                    return [
                      {l:"vx (N)", v:vx, c:C.cyan},
                      {l:"vy (E)", v:vy, c:C.green},
                      {l:"vz (D)", v:vz, c:C.amber},
                    ];
                  })().map(({l,v,c})=>(
                    <div key={l} style={{ background:C.surface, borderRadius:7, padding:"10px 12px" }}>
                      <div style={{ ...LBL, fontSize:9, marginBottom:5 }}>{l}</div>
                      <div style={{ ...MONO, fontSize:16, color:c }}>
                        {v.toFixed(4)}<span style={{ fontSize:10, color:C.txtSec, marginLeft:3 }}>m/s</span>
                      </div>
                    </div>
                  ))}
                </div>
              </div>
            </div>
          )}

          {/* ════════ SYSTEM TAB ════════ */}
          {tab==="system" && (
            <div style={{ display:"flex", flexDirection:"column", gap:14 }}>

              {/* Thread status */}
              <div style={{ ...PANEL, padding:14 }}>
                <div style={{ ...LBL, marginBottom:12 }}>THREAD PIPELINE</div>
                <div style={{ display:"grid", gridTemplateColumns:"repeat(3,1fr)", gap:10 }}>
                  {[
                    {n:"HIGH-FREQ THREAD",  d:"EKF predict/correct",  rate:"200 Hz", ms:"4.9",   ok:true, color:C.cyan},
                    {n:"LOW-FREQ THREAD",   d:"Grad·WKNN·PF·Resamp",  rate:"20 Hz",  ms:lfMs.toFixed(1), ok:lfMs<22, color:C.amber},
                    {n:"UI / CONSUMER",     d:"pollPose non-blocking", rate:"20 Hz",  ms:"6.1",   ok:true, color:C.green},
                  ].map(({n,d,rate,ms,ok,color})=>(
                    <div key={n} style={{ background:C.surface, borderRadius:8, padding:14 }}>
                      <div style={{ display:"flex", justifyContent:"space-between", alignItems:"center", marginBottom:8 }}>
                        <StatusDot ok={ok}/>
                        <span style={{ ...MONO, fontSize:10, color:ok?C.green:C.red }}>
                          {ok?"RUNNING":"SLOW"}
                        </span>
                      </div>
                      <div style={{ ...LBL, fontSize:9, marginBottom:4, color }}>{n}</div>
                      <div style={{ fontSize:11, color:C.txtSec, marginBottom:10 }}>{d}</div>
                      <div style={{ display:"flex", justifyContent:"space-between" }}>
                        <span style={{ ...MONO, fontSize:10, color:C.txtSec }}>{rate}</span>
                        <span style={{ ...MONO, fontSize:11, color }}>{ms} ms</span>
                      </div>
                    </div>
                  ))}
                </div>
              </div>

              {/* Ring buffers */}
              <div style={{ ...PANEL, padding:14 }}>
                <div style={{ ...LBL, marginBottom:12 }}>SPSC RING BUFFER OCCUPANCY</div>
                <div style={{ display:"grid", gridTemplateColumns:"repeat(4,1fr)", gap:10 }}>
                  {[
                    {n:"IMU RING",   cap:1024, fill:ringFills.imu,   c:C.cyan,   T:"ImuMeasurement"},
                    {n:"MAG RING",   cap:256,  fill:ringFills.mag,   c:C.green,  T:"MagMeasurement"},
                    {n:"STATE RING", cap:512,  fill:ringFills.state, c:C.amber,  T:"EKFState"},
                    {n:"POSE RING",  cap:128,  fill:ringFills.pose,  c:"#ff6688",T:"PositionEstimate"},
                  ].map(({n,cap,fill,c,T})=>{
                    const used = Math.max(1, Math.round(fill*cap));
                    const pct = (fill*100).toFixed(0);
                    return (
                      <div key={n} style={{ background:C.surface, borderRadius:8, padding:12 }}>
                        <div style={{ ...LBL, fontSize:9, marginBottom:3 }}>{n}</div>
                        <div style={{ fontSize:9, color:C.txtSec, fontFamily:C.mono, marginBottom:10 }}>{T}</div>
                        {/* Vertical fill bar */}
                        <div style={{ height:80, background:C.lift, borderRadius:5, overflow:"hidden", position:"relative", marginBottom:8 }}>
                          <div style={{
                            position:"absolute", bottom:0, left:0, right:0,
                            height:`${pct}%`,
                            background:`linear-gradient(0deg,${c}44,${c}22)`,
                            borderTop:`1px solid ${c}`,
                            transition:"height 0.4s"
                          }}/>
                          {/* Tick lines */}
                          {[25,50,75].map(p=>(
                            <div key={p} style={{ position:"absolute", left:0, right:0, bottom:`${p}%`, height:1, background:`${c}20` }}/>
                          ))}
                        </div>
                        <div style={{ display:"flex", justifyContent:"space-between" }}>
                          <span style={{ ...MONO, fontSize:11, color:c }}>{used}</span>
                          <span style={{ ...MONO, fontSize:10, color:C.txtSec }}>/{cap}</span>
                        </div>
                        <div style={{ ...MONO, fontSize:10, color:C.txtSec, marginTop:2 }}>{pct}%</div>
                      </div>
                    );
                  })}
                </div>
              </div>

              {/* Diagnostics table */}
              <div style={{ ...PANEL, padding:14 }}>
                <div style={{ ...LBL, marginBottom:12 }}>SYSTEM DIAGNOSTICS</div>
                <table style={{ width:"100%", borderCollapse:"collapse" }}>
                  <thead>
                    <tr>{["METRIC","VALUE","UNIT","STATUS"].map(h=>(
                      <th key={h} style={{ ...LBL, fontSize:9, padding:"6px 10px", textAlign:"left", borderBottom:`1px solid ${C.border}` }}>{h}</th>
                    ))}</tr>
                  </thead>
                  <tbody>
                    {[
                      ["IMU samples total",     imuN.toLocaleString(),                   "—",    "OK"  ],
                      ["Mag samples total",      Math.round(imuN/10).toLocaleString(),    "—",    "OK"  ],
                      ["PF update cycles",       pfN.toLocaleString(),                    "—",    "OK"  ],
                      ["Ring overflows",         "0",                                     "—",    "OK"  ],
                      ["LF cycle time",          lfMs.toFixed(2),                         "ms",   lfMs<22?"OK":"SLOW"],
                      ["Effective particles",    Math.round(neff),                        "/200", neff>100?"OK":"WARN"],
                      ["Position confidence",    (conf*100).toFixed(1),                  "%",    conf>0.5?"OK":"LOW" ],
                      ["EKF cov trace",          covLast.toFixed(6),                      "—",    "OK"  ],
                      ["Quat norm residual",     (1 - Math.sqrt(quat.w**2+quat.x**2+quat.y**2+quat.z**2)).toFixed(9), "—", "OK"],
                      ["|B| at estimate",        magNow.norm.toFixed(2),                  "μT",   "OK"  ],
                    ].map(([m,v,u,s])=>(
                      <tr key={m}>
                        <td style={{ padding:"6px 10px", fontSize:12, color:C.txtSec, borderBottom:`1px solid ${C.border}22` }}>{m}</td>
                        <td style={{ padding:"6px 10px", ...MONO, fontSize:12, color:C.txtPri, borderBottom:`1px solid ${C.border}22` }}>{v}</td>
                        <td style={{ padding:"6px 10px", ...MONO, fontSize:11, color:C.txtSec, borderBottom:`1px solid ${C.border}22` }}>{u}</td>
                        <td style={{ padding:"6px 10px", borderBottom:`1px solid ${C.border}22` }}>
                          <span style={{
                            ...MONO, fontSize:10, padding:"2px 7px", borderRadius:3,
                            background: s==="OK"?"rgba(0,232,150,0.1)":s==="WARN"?"rgba(255,176,32,0.1)":"rgba(255,51,85,0.1)",
                            color:      s==="OK"?C.green:s==="WARN"?C.amber:C.red,
                            border:`1px solid ${s==="OK"?"rgba(0,232,150,0.2)":s==="WARN"?"rgba(255,176,32,0.2)":"rgba(255,51,85,0.2)"}`,
                          }}>{s}</span>
                        </td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            </div>
          )}

        </main>
      </div>

      <style>{`
        * { box-sizing: border-box; margin: 0; padding: 0; }
        ::-webkit-scrollbar { width: 5px; height: 5px; }
        ::-webkit-scrollbar-track { background: ${C.bg}; }
        ::-webkit-scrollbar-thumb { background: ${C.border}; border-radius: 3px; }
        @keyframes pulse { 0%,100%{opacity:1} 50%{opacity:0.4} }
      `}</style>
    </div>
  );
}
