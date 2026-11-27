/* =========================================================================
   Mechanism: spiral-ridge bicycle wheel climbing a longitudinal road step.
   Idea from wheel_idea.pdf p.3: a spiral ridge on each sidewall that sticks out more
   towards the hub. When the wheel is pushed sideways against a step that runs along
   the road, the step's top corner slips into the groove between two ridges. As the
   wheel rolls, the ridge above the corner moves outward (a scroll cam), so the corner is
   carried out along the spiral and the hub rises until the tread sits at step height.

   Revised after the static check in ../../physics_check.py:
   - two interleaved spirals (same 9.5 cm lift per turn, a groove every half turn)
   - a support lip at each ridge tip that rests on the flat step top instead of the sharp corner
   - stick-out kept at 6.8 mm or more out to the tyre, tapering to 4 mm only in the last 1 cm
   - spiral trimmed to r >= 18.7 cm: the inner part never meets a step under ~6 cm
   Deep-rim version: the spokes stay as they are. The ridges are moulded onto the sidewalls of a
   68 mm deep rim (r 23.8-30.6 cm) and continue as rubber lugs on the tyre sidewall (outer 3.4 cm).
   A ridge is only needed down to R - step - groove gap (24.5 cm for a 4.8 cm step), so the rim covers
   it. The stick-out slope drops from 0.3 to 0.09: the ridge above the corner only has to reach ~4 mm
   further than the one below it, one groove (4.75 cm) further out. Disc brake: rim brakes cannot work.

   Driver variable theta = wheel rotation in degrees. One cycle = 720 (two wheel turns):
   approach the step, engage, climb, mount, ride off the end ramp and steer back.
   Everything below is a closed-form function of the cycle angle.

   Axes: +X = direction of travel, +Y = up, step occupies z < 0 with its top corner on z = 0.
   Scene unit = 34 cm (a 700c wheel's radius). Numbers are rounded for clarity.
   ========================================================================= */
import { HUES, D2R, mod, clamp01, smooth } from '../kit.js';

// ---------- geometry (scene units, 1 unit = 34 cm) ----------
const U_CM = 34;
const R = 1.0;                 // tread radius
const TW = 0.05;               // tyre half width
const RIM_OUT = 0.9;           // rim edge under the tyre (30.6 cm)
const RIM_IN = 0.7;            // spoke bed of the 68 mm deep rim (23.8 cm)
const RIM_HALF_OUT = 0.041, RIM_HALF_IN = 0.03;   // rim half widths at the tyre and at the spoke bed
const rimHalf = (r) => RIM_HALF_IN + (RIM_HALF_OUT - RIM_HALF_IN) * clamp01((r - RIM_IN) / (RIM_OUT - RIM_IN));
const H = 0.14;                // step height (4.8 cm)
const LEAD = 0.28;             // radius gained per wheel turn along one spiral (9.5 cm)
const STARTS = 2;              // interleaved spirals
const T = 6 / 10 / U_CM;        // ridge radial thickness: 6 mm, the strength/weight balance in physics_check.py [14]
const LIP = 0.01;              // support lip hangs this far past the ridge's underside (3.4 mm)
const LIP_W = 0.01;            // support lip width at the ridge tip
const K = 0.09;                // extra stick-out per unit of radius towards the hub (4.3 mm per groove)
const E_HOLD = 0.02;           // stick-out kept out to the tyre zone (6.8 mm)
const E_END = 0.012;           // stick-out at the very end, on the tyre shoulder (4 mm)
const TAPER = 0.03;            // the last 1 cm of radius tapers from E_HOLD to E_END
const R_IN = 0.72;             // spiral starts on the rim here (24.5 cm = R - step - groove gap)
const R_END = R - T / 2 - LIP; // spiral ends with its lip flush with the tread
const CYCLE = 720;
const TH_CONTACT = 100;        // side of the wheel reaches the step
const TH_TOP = 366;            // engaged spiral's end passes the bottom: tread is at step height
const TH_MOUNTED = 470;        // wheel has moved over onto the step
// wheel-frame angle of each spiral's outer end; spiral 0 is the one that lifts in this cycle
const A_END = Array.from({ length: STARTS }, (_, j) => (-90 + TH_TOP - (360 / STARTS) * j) * D2R);
const A_LEN = (R_END - R_IN) / LEAD * 2 * Math.PI;
const Z_LANE = 0.5;            // wheel mid-plane in its lane, right of the step
const Z_ON = -0.45;            // riding on top of the step
const W_B = 0.85;              // step width
const PERIOD = R * CYCLE * D2R;                        // road travelled per cycle (4 pi R)
const BLK_A = -1.0;            // step starts here (road coordinate)
const RAMP_0 = R * 540 * D2R;  // end ramp starts
const BLK_B = RAMP_0 + 1.2;    // step ends
const TH_BACK0 = 610, TH_BACK1 = 642;                  // steer back into the lane

const rOf = (a, j = 0) => R_END - LEAD * (A_END[j] - a) / (2 * Math.PI);   // spiral j's radius at wheel-frame angle a
const onSpiral = (a, j = 0) => a >= A_END[j] - A_LEN && a <= A_END[j];
function stick(r) {            // how far the ridge tip sticks out past the tyre
  const rT = R_END - TAPER;
  const cone = E_HOLD + K * Math.max(0, rT - r);
  return cone + (E_END - cone) * clamp01((r - rT) / TAPER);
}
const road = (phi) => R * phi * D2R;                                    // road position of the wheel this cycle

// deepest point of the engaged spiral's lip, below the hub: that is where it rests on the step
function grip(phi) {
  const th = phi * D2R;
  let best = -1, bx = 0;
  for (let k = -40; k <= 40; k++) {
    const b = -Math.PI / 2 + k * 0.015;
    const a = b + th;
    if (!onSpiral(a)) continue;
    const rr = rOf(a) + T / 2 + LIP;
    const d = -rr * Math.sin(b);
    if (d > best) { best = d; bx = rr * Math.cos(b); }
  }
  return { depth: best, x: bx };
}
// radius of the engaged ridge straight below the hub
const engagedR = (phi) => rOf(-Math.PI / 2 + phi * D2R);

// hub height above the road
function ground(phi) {
  const u = road(phi);
  if (phi < TH_TOP) return 0;
  if (u <= RAMP_0) return H;
  return H * clamp01((BLK_B - u) / (BLK_B - RAMP_0));
}
function hubY(phi) {
  let y = R + ground(phi);
  if (phi >= TH_CONTACT && phi < TH_TOP) y = Math.max(y, H + grip(phi).depth);
  return y;
}
// sideways position of the wheel mid-plane when pushed against the step. Any ridge part that hangs
// below the step top (y < H, beside the step face) holds the wheel off the face by its stick-out;
// otherwise the tyre sidewall rests on the face. Scans every spiral around the bottom of the wheel,
// with a soft 0.5 mm band so the wheel eases in as a ridge rises past the corner.
let pzPhi = NaN, pzVal = 0;   // pose, readouts and the hold check all ask for the same angle each frame
function pressedZ(phi) {
  if (phi === pzPhi) return pzVal;
  pzPhi = phi;
  pzVal = pressedZRaw(phi);
  return pzVal;
}
function pressedZRaw(phi) {
  const th = phi * D2R, Y = hubY(phi);
  let out = 0;
  const test = (a, j, b) => {
    const r = rOf(a, j);
    const yLow = Y + (r + T / 2 + LIP) * Math.sin(b);     // lowest edge of this ridge section
    const w = clamp01((H - 0.0005 - yLow) / 0.0015);   // the engaged lip sits exactly at H and is left out
    if (w > 0) out = Math.max(out, stick(r) * w);
  };
  for (let i = -45; i <= 45; i++) {
    const b = -Math.PI / 2 + i * 0.02;
    for (let j = 0; j < STARTS; j++) for (let k = -3; k <= 3; k++) {
      const a = b + th + 2 * Math.PI * k;
      if (onSpiral(a, j)) test(a, j, b);
    }
  }
  // the grid can step over a spiral's end, so test both ends exactly
  for (let j = 0; j < STARTS; j++) for (const a of [A_END[j], A_END[j] - A_LEN]) {
    const b = mod(a - th + Math.PI / 2 + Math.PI, 2 * Math.PI) - Math.PI - Math.PI / 2;
    if (Math.abs(b + Math.PI / 2) <= 0.9) test(a, j, b);
  }
  return TW + out;
}
// how far the engaged ridge reaches over the step top past whatever holds the wheel off the face
const holdWidth = (phi) => stick(engagedR(phi)) - (pressedZ(phi) - TW);
// slip-off check (physics_check.py [9]-[10]): a convex step corner of radius RC. If the ridge reaches
// past the curved part, its tip sits on the flat top and the push is straight up. If the tip sits on
// the curve, the contact pushes the wheel away by tan(a) of the load, which friction must hold.
const RC = 0.3 / U_CM;          // corner rounding, 3 mm
const MU_WET = 0.3;
function slipCheck(phi) {
  const o = holdWidth(phi);
  if (o >= RC) return { text: '끝이 평평한 윗면 (안전)', cls: 'on' };
  const s = (RC - o) / RC, ratio = s / Math.sqrt(1 - s * s);
  return ratio <= MU_WET ? { text: `곡면, 마찰로 버팀 (${ratio.toFixed(2)})`, cls: '' } : { text: `빠질 수 있음 (${ratio.toFixed(2)})`, cls: 'hot' };
}
function wheelZ(phi) {
  if (phi < TH_CONTACT) return Z_LANE + (pressedZ(TH_CONTACT) - Z_LANE) * smooth(8, TH_CONTACT, phi);
  if (phi < TH_TOP) return pressedZ(phi);
  if (phi < TH_BACK0) return pressedZ(TH_TOP - 0.01) + (Z_ON - pressedZ(TH_TOP - 0.01)) * smooth(TH_TOP + 4, TH_MOUNTED, phi);
  return Z_ON + (Z_LANE - Z_ON) * smooth(TH_BACK0, TH_BACK1, phi);
}
const lift = (phi) => (hubY(phi) - R) * U_CM;

// where the climb starts: the engaged ridge's lip comes down onto the step
const TH_ENGAGE = (() => {
  let lo = TH_CONTACT, hi = TH_TOP - 1;
  for (let i = 0; i < 40; i++) { const m = (lo + hi) / 2; if (H + grip(m).depth > R) hi = m; else lo = m; }
  return hi;
})();

const C = { trap: HUES.blue, engage: HUES.ochre, climb: HUES.red, ride: HUES.grey };

export default {
  id: 'spiralwheel',
  meta: {
    pageTitle: '나선 돌기 바퀴는 어떻게 단차를 넘을까',
    fig: 'Fig. 01',
    caption: '자전거 바퀴 · 딥 림 일체형 나선 돌기 · 세로 단차 극복',
    title: '<em>나선 돌기</em>로 세로 단차를 넘는 바퀴',
    lede: '도로와 나란한 단차에 바퀴 옆면이 끼면 넘어지기 쉽습니다. 딥 림과 타이어 옆면에 이어진 나선 돌기가 단차 모서리를 물고, 바퀴가 구르는 힘으로 바퀴를 단차 위로 올립니다.',
    titleBlock: { title: '나선 돌기 바퀴 (딥 림 일체형)', dwg: 'BW-SPR-003', scale: 'NTS' },
    alt: '옆면에 나선 돌기가 있는 자전거 바퀴가 세로 단차를 타고 오르는 3D 모델',
    layout: 'sheet',
  },
  cycle: CYCLE,
  start: 40,
  phases: [
    { name: '단차에 끼임', nick: '끼임', list: '끼임', short: '끼임', key: '옆면 접촉', color: C.trap,
      text: '바퀴가 도로와 나란한 단차 쪽으로 밀려 옆면이 단차 모서리에 닿습니다. 보통 바퀴라면 모서리가 옆으로만 밀 뿐 위로 올려 주지 못해서, 타이어가 미끄러지며 넘어지기 쉽습니다. 이 바퀴는 나선이 두 줄이라 반 바퀴마다 돌기 사이 홈이 돌아오고, 모서리가 그 홈으로 들어갑니다.' },
    { name: '맞물림', nick: '물기', list: '맞물림', short: '맞물림', key: '돌기가 내려옴', color: C.engage,
      text: '바퀴가 구르면 맨 아래 나선의 반지름이 커져서, 모서리 위의 돌기가 내려와 단차에 얹힙니다. 돌기는 중심 쪽으로 한 홈마다 약 4 mm씩 더 튀어나와 아래쪽 돌기보다 단차 위로 더 덮입니다. 비스듬한 아랫면은 볼록한 모서리에서 효과가 없어서, 덮는 폭을 모서리 둥글기(약 3 mm)보다 넓게 유지합니다.' },
    { name: '상승', nick: '들기', list: '상승', short: '상승', key: '바퀴가 올라감', color: C.climb,
      text: '돌기가 모서리에 걸린 채로 바퀴가 계속 구릅니다. 나선은 회전을 바깥쪽 움직임으로 바꾸는 캠이라, 한 바퀴에 약 9.5 cm씩 바퀴 중심이 올라가 4.8 cm 단차를 반 바퀴 남짓에 넘습니다. 돌출을 타이어 근처까지 약 7 mm 이상 유지해서 끝까지 모서리를 놓치지 않고, 필요한 마찰계수는 0.05 정도라 젖은 노면에서도 충분합니다.' },
    { name: '올라탐', nick: '안착', list: '올라탐', short: '올라탐', key: '단차 위 주행', color: C.ride,
      text: '나선 끝(림을 지나 타이어 옆면 고무 돌기로 이어진 부분)이 모서리를 지나면 타이어 바닥이 단차 윗면 높이에 있고, 바퀴는 옆으로 옮겨 단차 위를 달립니다. 끝부분 돌출은 4 mm로 줄였지만 코너에서 30°보다 많이 기울이면 노면에 닿을 수 있어 실물 확인이 필요합니다. 경사로에서 내려와 차선으로 돌아가면 같은 과정이 반복됩니다.' },
  ],
  bounds: () => [0, TH_CONTACT, TH_ENGAGE, TH_TOP],
  instances: { count: 1, label: '바퀴', short: '바퀴', offset: [0] },
  driver: {
    inputLabel: '주행 속도',
    inputHint: '자전거 속도입니다. 빠를수록 바퀴가 빨리 돌고 같은 거리에서 단차를 넘습니다.',
    input: 0.3,
    target: (x) => 5 + 20 * x,                                  // km/h
    inputFormat: (x) => `${Math.round(5 + 20 * x)} km/h`,
    inertia: 2,
    degPerSec: (kmh) => (kmh / 3.6 / (R * U_CM / 100)) / D2R,   // wheel rad/s -> deg/s
  },
  speeds: [40, 12, 3],
  speed: 12,
  gauge: { max: 6, red: H * U_CM, minor: 0.5, major: 1, label: '상승 · CM', unit: 'cm',
    value: (s) => lift(s.phi[0]), readout: (v) => v.toFixed(1) },
  plot: { label: '바퀴 중심 높이 vs 회전각', x: (phi) => phi / CYCLE, y: (phi) => lift(phi), yUnit: 'cm',
    xTicks: ['0°', '바퀴 회전각', '720°'], yMin: 5.5 },
  chart: {
    label: '주행 차트',
    note: '드래그하면 두 바퀴 회전 동안의 과정을 앞뒤로 볼 수 있습니다. 빨간 구간에서 바퀴가 단차 높이만큼 올라갑니다.',
    markers: [{ at: TH_ENGAGE, kind: 'tick' }, { at: TH_TOP, kind: 'tick' }],
  },
  layers: [{ key: 'ridges', label: '나선 돌기', on: true }, { key: 'forces', label: '힘 화살표', on: true }],
  view: { target: [0.05, 0.95, -0.15], dir: [1.15, 0.62, -2.1], radius: 1.55, radiusFigure: 1.5, radiusCompact: 1.8,
    minDist: 3, maxDist: 25, box: [[-1.25, 0, -0.75], [1.25, 2.2, 0.75]] },
  compactCallouts: [1, 2, 3, 5],

  build(kit, { state }) {
    const { THREE, part, ghost, toon, M, lineMat, markLine, scene } = kit;
    const root = new THREE.Group();
    scene.add(root);
    const zCyl = (r, len, seg = 32) => new THREE.CylinderGeometry(r, r, len, seg).rotateX(Math.PI / 2);
    const V = (x, y, z) => new THREE.Vector3(x, y, z);
    const phaseColor = (phi) => (phi < TH_CONTACT ? C.trap : phi < TH_ENGAGE ? C.engage : phi < TH_TOP ? C.climb : C.ride);

    /* ---------- road: edge lines and lane dashes that scroll with the wheel ---------- */
    const roadLines = [V(-7, 0, 1.45), V(7, 0, 1.45), V(-7, 0, -W_B - 0.5), V(7, 0, -W_B - 0.5)];
    root.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(roadLines), lineMat));
    const DASH = PERIOD / 8;
    const dashPts = [];
    for (let k = -6; k <= 6; k++) { dashPts.push(V(k * DASH, 0, 1.05), V(k * DASH + DASH * 0.45, 0, 1.05)); }
    const dashes = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(dashPts), lineMat);
    root.add(dashes);

    /* ---------- the step: a raised strip with an end ramp, repeated every cycle ---------- */
    const shape = new THREE.Shape([new THREE.Vector2(BLK_A, 0), new THREE.Vector2(BLK_B, 0), new THREE.Vector2(RAMP_0, H), new THREE.Vector2(BLK_A, H)]);
    const blkGeo = new THREE.ExtrudeGeometry(shape, { depth: W_B, bevelEnabled: false }).translate(0, 0, -W_B);
    const cornerMat = new THREE.LineBasicMaterial({ color: C.engage });
    const cornerGeo = new THREE.BufferGeometry().setFromPoints([V(BLK_A, H, 0.002), V(RAMP_0, H, 0.002), V(BLK_B, 0, 0.002)]);
    const blocks = [-1, 0, 1].map(() => {
      const g = new THREE.Group();
      g.add(part(blkGeo, M.valve));
      g.add(new THREE.Line(cornerGeo, cornerMat));
      root.add(g);
      return g;
    });

    /* ---------- the wheel ---------- */
    const wheelPos = new THREE.Group();     // follows the hub
    root.add(wheelPos);
    const wheel = new THREE.Group();        // turns
    wheelPos.add(wheel);
    const TT = TW;
    wheel.add(part(new THREE.TorusGeometry(R - TT, TT, 16, 140), M.rubber, { edges: false }));
    wheel.add(part(zCyl(0.07, 0.26, 24), M.steel));
    const spokes = [];
    for (let k = 0; k < 24; k++) {
      const a = (k / 24) * Math.PI * 2, rr = RIM_IN - 0.005;
      spokes.push(V(0, 0, k % 2 ? 0.11 : -0.11), V(Math.cos(a) * rr, Math.sin(a) * rr, 0));
    }
    wheel.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(spokes), lineMat));
    const mark = markLine(0.12, R - 2 * TT - 0.05);
    mark.position.z = -TW - 0.002;
    wheel.add(mark);

    // a closed (radius, sideways) outline turned about the axle
    const turned = (pts, seg = 140) => new THREE.LatheGeometry([...pts, pts[0]].map(([r, zz]) => new THREE.Vector2(r, zz)), seg).rotateX(Math.PI / 2);
    // 68 mm deep rim: the ridges are moulded onto its sidewalls
    const rimGroup = new THREE.Group();
    wheel.add(rimGroup);
    rimGroup.add(part(turned([[RIM_IN, -RIM_HALF_IN], [RIM_OUT, -RIM_HALF_OUT], [RIM_OUT, RIM_HALF_OUT], [RIM_IN, RIM_HALF_IN]]), M.steel));
    // disc brake rotor on the left of the hub: the rim sidewall carries ridges, so no rim brake
    const rotor = part(turned([[0.17, -0.004], [0.235, -0.004], [0.235, 0.004], [0.17, 0.004]], 72), M.dark);
    rotor.position.z = -0.125;
    wheel.add(rotor);
    const spider = [];
    for (let k = 0; k < 6; k++) { const a = k / 6 * Math.PI * 2; spider.push(V(Math.cos(a) * 0.07, Math.sin(a) * 0.07, -0.125), V(Math.cos(a) * 0.175, Math.sin(a) * 0.175, -0.125)); }
    wheel.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(spider), lineMat));

    // spiral ridge: an L-shaped section swept along each spiral. In (radius, sideways) it runs from the
    // cover out to the tip, and the support lip hangs past the underside at the tip.
    const profile = (r) => {
      const ri = r - T / 2, ro = r + T / 2, zt = TW + stick(r), zl = zt - LIP_W;
      const zb = r < RIM_OUT ? rimHalf(r) - 0.003 : Math.sqrt(Math.max(0, TT * TT - (r - (R - TT)) ** 2)) - 0.004;
      return [[ri, zb], [ro, zb], [ro, zl], [ro + LIP, zl], [ro + LIP, zt], [ri, zt]];
    };
    const CAPS = [[0, 1, 2], [0, 2, 5], [2, 3, 4], [2, 4, 5]];
    const angleAt = (r, j) => A_END[j] - (R_END - r) / LEAD * 2 * Math.PI;
    function ridgeGeometry(side, j, rLo, rHi) {
      const pos = [];
      const P3 = (a, q) => V(Math.cos(a) * q[0], Math.sin(a) * q[0], side * q[1]);
      const e1 = new THREE.Vector3(), e2 = new THREE.Vector3(), nrm = new THREE.Vector3();
      const tri = (v0, v1, v2, hint) => {   // keep every face pointing outward
        nrm.crossVectors(e1.subVectors(v1, v0), e2.subVectors(v2, v0));
        const vs = nrm.dot(hint) < 0 ? [v0, v2, v1] : [v0, v1, v2];
        vs.forEach((v) => pos.push(v.x, v.y, v.z));
      };
      const a0 = Math.max(A_END[j] - A_LEN, angleAt(rLo, j)), a1 = Math.min(A_END[j], angleAt(rHi, j));
      const N = Math.max(24, Math.round((a1 - a0) / (2 * Math.PI) * 120));   // ~3 degrees per segment
      const probe = profile(rOf(a0, j));
      let area = 0;
      probe.forEach((q, e) => { const n = probe[(e + 1) % 6]; area += q[0] * n[1] - n[0] * q[1]; });
      const sgn = Math.sign(area);
      for (let i = 0; i < N; i++) {
        const aa = a0 + (a1 - a0) * (i / N), ab = a0 + (a1 - a0) * ((i + 1) / N);
        const pa = profile(rOf(aa, j)), pb = profile(rOf(ab, j));
        const am = (aa + ab) / 2;
        for (let e = 0; e < 6; e++) {
          const f = (e + 1) % 6;
          const dx = pa[f][0] - pa[e][0], dy = pa[f][1] - pa[e][1];
          const hint = V(Math.cos(am) * dy * sgn, Math.sin(am) * dy * sgn, -side * dx * sgn);
          const A = P3(aa, pa[e]), B = P3(aa, pa[f]), Cc = P3(ab, pb[f]), D = P3(ab, pb[e]);
          tri(A, B, Cc, hint); tri(A, Cc, D, hint);
        }
      }
      [[a0, -1], [a1, 1]].forEach(([a, dir]) => {
        const q = profile(rOf(a, j)), hint = V(-Math.sin(a) * dir, Math.cos(a) * dir, 0);
        CAPS.forEach(([x, y, z]) => tri(P3(a, q[x]), P3(a, q[y]), P3(a, q[z]), hint));
      });
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
      g.computeVertexNormals();
      return g;
    }
    // aluminium on the rim, rubber lugs on the tyre sidewall
    const ridges = new THREE.Group();
    wheel.add(ridges);
    const ridgesL = [], tyreLugsL = [];
    for (let j = 0; j < STARTS; j++) for (const side of [-1, 1]) {
      const onRim = part(ridgeGeometry(side, j, R_IN, RIM_OUT), M.alloy);
      const onTyre = part(ridgeGeometry(side, j, RIM_OUT, R_END), M.rubber);
      ridges.add(onRim, onTyre);
      if (side < 0) { ridgesL.push(onRim); tyreLugsL.push(onTyre); }
    }
    const ridgeL = ridgesL[0];

    /* ---------- contact marker and force arrows ---------- */
    const dotMat = new THREE.MeshBasicMaterial({ color: C.engage, depthTest: false, transparent: true });
    const dot = new THREE.Mesh(new THREE.SphereGeometry(0.03, 16, 12), dotMat);
    dot.renderOrder = 6;
    root.add(dot);
    const forces = new THREE.Group();
    root.add(forces);
    const pushArrow = new THREE.ArrowHelper(V(0, 0, -1), V(0, 0, 0), 0.4, C.trap, 0.1, 0.07);
    const liftArrow = new THREE.ArrowHelper(V(0, 1, 0), V(0, 0, 0), 0.4, C.climb, 0.1, 0.07);
    [pushArrow, liftArrow].forEach((a) => { a.line.material.depthTest = false; a.cone.material.depthTest = false; a.renderOrder = 7; forces.add(a); });

    /* ---------- pose ---------- */
    const contact = V(0, H, 0);
    // a point on the nearest step's top corner, so its labels never point at empty road
    const onStep = (v, x, z) => {
      let best = x, dist = Infinity;
      blocks.forEach((b) => { const x0 = b.position.x + BLK_A + 0.1, x1 = b.position.x + RAMP_0; const c = Math.min(Math.max(x, x0), x1); if (Math.abs(c - x) < dist) { dist = Math.abs(c - x); best = c; } });
      return v.set(best, H, z);
    };
    function pose(theta, dt, s) {
      const phi = s.phi[0];
      const u = road(phi);
      const y = hubY(phi), z = wheelZ(phi);
      wheelPos.position.set(0, y, z);
      wheel.rotation.z = -phi * D2R;
      blocks.forEach((b, k) => { b.position.x = (k - 1) * PERIOD - u; });
      dashes.position.x = -mod(u, DASH);

      const col = phaseColor(phi);
      const engaged = phi >= TH_CONTACT && phi < TH_TOP;
      cornerMat.color.set(engaged ? col : '#8a93a3');
      const g = grip(phi);
      // the support lip resting on the step top just past the corner, or the tyre on the ground
      if (engaged) contact.set(g.x, H, z - (TW + stick(engagedR(phi)) - LIP_W / 2)); else contact.set(0, y - R, z - TW);
      dot.position.copy(contact);
      dot.visible = phi >= TH_CONTACT - 20 && phi < TH_TOP + 10;
      dotMat.color.set(col);
      dotMat.opacity = phi < TH_CONTACT ? smooth(TH_CONTACT - 20, TH_CONTACT, phi) : 1;

      // sideways push while the wheel is pressed against the step
      const push = phi < TH_TOP ? smooth(20, TH_CONTACT, phi) : 1 - smooth(TH_TOP, TH_TOP + 30, phi);
      pushArrow.visible = push > 0.02;
      pushArrow.position.set(0, y, z + 0.32);
      pushArrow.setLength(Math.max(0.12, 0.3 * push), 0.09, 0.06);
      // the corner pushes up on the ridge while it carries the wheel
      const up = phi >= TH_ENGAGE && phi < TH_TOP ? smooth(TH_ENGAGE, TH_ENGAGE + 15, phi) * (1 - smooth(TH_TOP - 12, TH_TOP, phi)) : 0;
      liftArrow.visible = up > 0.02;
      liftArrow.position.set(contact.x, H - 0.38, contact.z);
      liftArrow.setLength(0.36 * Math.max(0.3, up), 0.1, 0.07);
    }

    const contactText = (phi) => {
      if (phi < TH_CONTACT) return '노면만 닿음';
      if (phi < TH_ENGAGE) return { text: '모서리가 홈 안에', cls: 'on' };
      if (phi < TH_TOP) return { text: '돌기가 모서리에 걸림', cls: 'hot' };
      return ground(phi) > 0.001 ? '단차 윗면' : '노면';
    };
    return {
      root,
      pose,
      setLayer(key, on) {
        if (key === 'ridges') ridges.visible = on;
        if (key === 'forces') forces.visible = on;
      },
      callouts: [
        { n: 1, name: '타이어', at: (v) => wheelPos.localToWorld(v.set(-0.68, 0.68, -TW)) },
        { n: 2, name: '림 일체형 나선 돌기 (2줄)', at: (v) => { const a = angleAt(0.8, 0), r = rOf(a); return ridgeL.localToWorld(v.set(Math.cos(a) * r, Math.sin(a) * r, -(TW + stick(r)))); } },
        { n: 3, name: '단차 모서리', at: (v) => onStep(v, -0.95, 0) },
        { n: 4, name: '단차 (연석)', at: (v) => onStep(v, 0.9, -0.6) },
        { n: 5, name: '받침 립 접촉점', at: (v) => v.copy(contact) },
        { n: 6, name: '허브', at: (v) => wheelPos.localToWorld(v.set(0, 0, -0.13)) },
        { n: 7, name: '딥 림 (높이 6.8 cm)', at: (v) => wheelPos.localToWorld(v.set(0.6, -0.42, -rimHalf(0.73))) },
        { n: 10, name: '타이어 옆면 고무 돌기', at: (v) => { const a = angleAt(0.95, 0), r = rOf(a); return tyreLugsL[0].localToWorld(v.set(Math.cos(a) * r, Math.sin(a) * r, -(TW + stick(r)))); } },
        { n: 11, name: '디스크 브레이크 로터', at: (v) => wheelPos.localToWorld(v.set(-0.15, -0.14, -0.125)) },
        { n: 8, name: '반대쪽 나선 (거울 대칭)', at: (v) => wheelPos.localToWorld(v.set(0, 0.92, TW + 0.01)) },
        { n: 9, name: '노면', at: (v) => v.set(0.8, 0, 1.2) },
      ],
      readouts: [
        { label: '바퀴 높이', value: ({ phi }) => ({ text: `+${lift(phi).toFixed(1)} cm`, cls: lift(phi) > 0.05 ? 'on' : '' }) },
        { label: '단차 모서리', value: ({ phi }) => contactText(phi) },
        { label: '걸린 나선 반지름', value: ({ phi }) => (phi >= TH_CONTACT && phi < TH_TOP ? `${(engagedR(phi) * U_CM).toFixed(1)} cm` : '-') },
        { label: '빠짐 판정', value: ({ phi }) => (phi >= TH_CONTACT && phi < TH_TOP ? slipCheck(phi) : '-') },
        { label: '붙잡는 폭', value: ({ phi }) => (phi >= TH_CONTACT && phi < TH_TOP ? { text: `${(holdWidth(phi) * U_CM * 10).toFixed(1)} mm`, cls: 'on' } : '-') },
        { label: '진행 거리', value: ({ phi }) => `${(road(phi) * U_CM / 100).toFixed(2)} m` },
      ],
    };
  },
};
