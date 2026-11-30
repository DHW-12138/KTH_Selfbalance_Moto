// Four LQI slides (16:9) meant to be merged into a larger deck: no title
// slide, byline or slide numbers. Build from tum_mujoco_v1/:
//   python docs/slides/make_figures.py [results/lqi_validation/<run>]   # figure + equation images
//   NODE_PATH=<dir with pptxgenjs> node docs/slides/build_slides.js
// Equations are LaTeX-style images (matplotlib mathtext, Computer Modern) placed
// at their natural size; videos come from docs/lqi_videos.
const fs = require("fs");
const path = require("path");
const pptxgen = require("pptxgenjs");

const HERE = __dirname;
const DOCS = path.resolve(HERE, "..");
const OUT = path.join(HERE, "lqi_slides.pptx");
const APPLY_THEME = process.env.PPTX_APPLY_THEME;
const EQ = JSON.parse(fs.readFileSync(path.join(HERE, "equations.json"), "utf8"));

const THEME = {
  name: "LQI Motorcycle",
  headFontFace: "Calibri",
  bodyFontFace: "Calibri",
  colors: {
    dk1: "0B0B0B", lt1: "FFFFFF", dk2: "1F2A37", lt2: "EEF4FC",
    accent1: "2A78D6", accent2: "EB6834", accent3: "1BAF7A", accent4: "EDA100",
    accent5: "6250D6", accent6: "E34948", hlink: "2A78D6", folHlink: "6250D6",
  },
};
const MUTED = "6B6A66";
const GRID = "E1E0D9";

const pres = new pptxgen();
pres.layout = "LAYOUT_WIDE"; // 13.333 x 7.5 in
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
const C = pres.SchemeColor;

pres.defineSlideMaster({
  title: "LQI_CONTENT",
  background: { color: "FFFFFF" },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: 0.6, y: 0.35, w: 12.1, h: 0.8,
      fontSize: 30, bold: true, color: C.text1, align: "left", valign: "middle", margin: 0 }, text: "" } },
  ],
});

const dataUri = (file) => "data:image/png;base64," + fs.readFileSync(file).toString("base64");
const text = (slide, value, opts) => slide.addText(value, { isTextBox: true, color: C.text1, ...opts });
const caption = (slide, value, opts) => text(slide, value, { fontSize: 12, color: MUTED, margin: 0, ...opts });

// Place an equation image at its natural size; returns its height.
function equation(slide, name, x, y, alt) {
  const [w, h] = EQ[name];
  slide.addImage({ path: path.join(HERE, `${name}.png`), x, y, w, h, altText: alt });
  return h;
}

function card(slide, x, y, w, h, name) {
  slide.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y, w, h, rectRadius: 0.12, objectName: name,
    fill: { color: C.background2 }, line: { color: C.background2 } });
}

function bullets(slide, items, opts) {
  text(slide, items.map((item, i) => ({ text: item, options: { bullet: { indent: 16 },
    breakLine: i < items.length - 1, paraSpaceAfter: 8 } })), { fontSize: 15, valign: "top", margin: 0, ...opts });
}

function stat(slide, x, y, w, value, label, color, name) {
  card(slide, x, y, w, 1.45, name);
  text(slide, value, { x: x + 0.22, y: y + 0.14, w: w - 0.44, h: 0.68, fontSize: 34, bold: true, color, margin: 0 });
  text(slide, label, { x: x + 0.22, y: y + 0.84, w: w - 0.44, h: 0.52, fontSize: 13, color: C.text2, margin: 0, valign: "top" });
}

const line = (slide, x, y, w, h, extra = {}) => slide.addShape(pres.shapes.LINE, {
  x, y, w, h, line: { color: C.text2, width: 1.75, ...extra } });

const CHART_TEXT = {
  titleFontSize: 12, titleFontFace: "+mn-lt", titleColor: THEME.colors.dk2,
  catAxisLabelFontSize: 10, valAxisLabelFontSize: 10, catAxisLabelColor: MUTED, valAxisLabelColor: MUTED,
  catAxisLabelFontFace: "+mn-lt", valAxisLabelFontFace: "+mn-lt", legendFontSize: 11, legendFontFace: "+mn-lt",
  catAxisTitle: "Speed (m/s)", showCatAxisTitle: true, catAxisTitleFontSize: 11, catAxisTitleColor: MUTED,
  catAxisTitleFontFace: "+mn-lt", catGridLine: { style: "none" },
};

// ---------- Slide 1: setup and control structure ----------
{
  const s = pres.addSlide({ masterName: "LQI_CONTENT" });
  s.addText("Gain-scheduled LQI with a straight-line outer loop", { placeholder: "title" });

  card(s, 0.6, 1.45, 5.75, 1.05, "goal card");
  text(s, [
    { text: "Goal  ", options: { bold: true, color: C.accent1 } },
    { text: "stay upright and hold a straight line at 1.5–12.5 m/s under roll and sideways disturbances" },
  ], { x: 0.82, y: 1.55, w: 5.35, h: 0.85, fontSize: 16, margin: 0, valign: "middle" });

  s.addImage({ path: path.join(HERE, "bike_render.png"), x: 0.6, y: 2.8, w: 2.55, h: 1.87,
    altText: "MuJoCo motorcycle model on the target line" });
  bullets(s, [
    "MuJoCo multibody model, 101 kg (TC Max approximation)",
    "TUM nonlinear tire forces",
    "Position-controlled steering servo, ±10 Nm",
  ], { x: 3.4, y: 2.85, w: 2.95, h: 1.85, fontSize: 14 });

  text(s, "Parameters of the paper's model, measured on the simulator", {
    x: 0.6, y: 4.95, w: 5.75, h: 0.35, fontSize: 14, bold: true, color: C.text2, margin: 0 });
  // Parameter table drawn from cells so the header symbols share the LaTeX rendering.
  const cols = [["sym_m", "101.0 kg"], ["sym_h", "0.458 m"], ["sym_L", "1.417 m"], ["sym_b", "0.699 m"], ["sym_Ixx", "27.5 kg·m²"]];
  const cw = 5.75 / cols.length, ty = 5.35, rh = 0.42;
  cols.forEach(([sym, value], i) => {
    const cx = 0.6 + i * cw;
    s.addShape(pres.shapes.RECTANGLE, { x: cx, y: ty, w: cw, h: rh, objectName: `param head ${i + 1}`,
      fill: { color: C.background2 }, line: { color: GRID, width: 0.75 } });
    s.addShape(pres.shapes.RECTANGLE, { x: cx, y: ty + rh, w: cw, h: rh, objectName: `param value ${i + 1}`,
      fill: { color: C.background1 }, line: { color: GRID, width: 0.75 } });
    const [w, h] = EQ[sym];
    equation(s, sym, cx + (cw - w) / 2, ty + (rh - h) / 2, sym.replace("sym_", ""));
    text(s, value, { x: cx, y: ty + rh, w: cw, h: rh, fontSize: 14, align: "center", valign: "middle", margin: 0 });
  });
  caption(s, "Steering sign calibrated in simulation; yaw rate within 5% of the paper's kinematics",
    { x: 0.6, y: 6.25, w: 5.75, h: 0.5 });

  // Block diagram, top to bottom, with measured-state feedback on the right.
  const bx = 6.95, bw = 4.75, pad = 0.2;
  const blocks = [
    { y: 1.45, h: 1.38, title: "Straight-line hold", fill: C.background2, ink: C.text1 },
    { y: 3.19, h: 1.42, title: "Gain-scheduled LQI", fill: C.accent1, ink: C.background1 },
    { y: 4.97, h: 0.95, title: "Integrate → steering-angle target, position servo", fill: C.background2, ink: C.text1 },
    { y: 6.28, h: 0.72, title: "Motorcycle (nonlinear MuJoCo model)", fill: C.background2, ink: C.text1 },
  ];
  blocks.forEach((b, i) => {
    s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x: bx, y: b.y, w: bw, h: b.h, rectRadius: 0.1,
      objectName: `block ${i + 1}`, fill: { color: b.fill }, line: { color: b.fill } });
    text(s, b.title, { x: bx + pad, y: b.y + 0.08, w: bw - 2 * pad, h: 0.3, fontSize: 15, bold: true,
      color: b.ink, margin: 0, valign: "middle" });
  });
  let y = blocks[0].y + 0.42;
  y += equation(s, "eq_outer", bx + pad, y, "phi_ref = (omega^2 e_y + 2 zeta omega v sin e_psi) / g") + 0.04;
  equation(s, "eq_omega", bx + pad, y, "omega scheduled from 0.1 to 0.5 rad/s with speed");
  y = blocks[1].y + 0.42;
  y += equation(s, "eq_state", bx + pad, y, "x = [phi - phi_ref, phi_dot, delta, integral of (phi - phi_ref)]^T") + 0.03;
  equation(s, "eq_law", bx + pad, y, "delta_dot = K(v) x");
  text(s, "DARE at 12 speeds, linear interpolation", { x: bx + pad + EQ.eq_law[0] + 0.2, y, w: bw - 2 * pad - EQ.eq_law[0] - 0.2,
    h: EQ.eq_law[1], fontSize: 12, color: C.background1, margin: 0, valign: "middle" });
  equation(s, "eq_servo", bx + pad, blocks[2].y + 0.42, "delta_cmd = integral of delta_dot; tau = kp (delta_cmd - delta) - kd delta_dot, |tau| <= 10 Nm");
  text(s, "tire forces, suspension, constant forward speed", { x: bx + pad, y: blocks[3].y + 0.4, w: bw - 2 * pad, h: 0.25,
    fontSize: 12, color: C.text2, margin: 0, valign: "middle" });

  const labels = ["lbl_phiref", "lbl_rate", "lbl_tau"];
  for (let i = 0; i < 3; i++) {
    const y1 = blocks[i].y + blocks[i].h, y2 = blocks[i + 1].y;
    line(s, bx + bw / 2, y1, 0, y2 - y1, { endArrowType: "triangle" });
    const [, lh] = EQ[labels[i]];
    equation(s, labels[i], bx + bw / 2 + 0.14, (y1 + y2) / 2 - lh / 2, labels[i]);
  }
  const fx = bx + bw + 0.42;
  const mid = (b) => b.y + b.h / 2;
  line(s, bx + bw, mid(blocks[3]), fx - bx - bw, 0);
  line(s, fx, mid(blocks[0]), 0, mid(blocks[3]) - mid(blocks[0]));
  for (const b of [blocks[0], blocks[1]]) {
    line(s, bx + bw, mid(b), fx - bx - bw, 0, { beginArrowType: "triangle" });
  }
  const [fw, fh] = EQ.lbl_feedback;
  equation(s, "lbl_feedback", fx + 0.1, (mid(blocks[0]) + mid(blocks[3])) / 2 - fh / 2, "measured phi, phi_dot, delta, v, y, psi");

  s.addNotes("Goal: keep the motorcycle upright and on a straight line from 1.5 to 12.5 m/s under disturbances. "
    + "The simulator is the MuJoCo port of the TUM motorcycle with a 101 kg TC Max approximation and a "
    + "position-controlled steering servo. The paper's lumped parameters were measured directly on the model. "
    + "The inner loop is the paper's gain-scheduled LQI: it outputs a steering-rate command, which is integrated "
    + "into an angle target for the servo. The outer loop uses the paper's phi_ref input to bring the bike back "
    + "to the line: in a coordinated turn the lateral acceleration is about g times the lean angle.");
}

// ---------- Slide 2: untuned oscillates, tuned works ----------
{
  const s = pres.addSlide({ masterName: "LQI_CONTENT" });
  s.addText("Paper-model gains oscillate; per-speed tuning fixes it", { placeholder: "title" });
  s.addImage({ path: path.join(HERE, "fig_untuned_vs_tuned.png"), x: 0.6, y: 1.45, w: 7.4, h: 4.9,
    altText: "Roll angle and servo torque at 4 m/s from a 3 degree initial roll: untuned gains limit-cycle with the servo at ±10 Nm, tuned gains settle in about 2 s" });
  caption(s, "4 m/s, 3° initial roll (case not used for tuning)", { x: 0.6, y: 6.45, w: 7.4, h: 0.35 });

  stat(s, 8.45, 1.45, 2.05, "76 / 78", "held-out cases recovered, tuned", C.accent1, "stat tuned");
  stat(s, 10.65, 1.45, 2.05, "8 / 39", "same cases, untuned paper design", C.accent2, "stat untuned");
  bullets(s, [
    "Untuned: servo pinned at ±10 Nm, roll loop limit-cycles. A 30 Nm servo still oscillates: the design bandwidth is too high for the unmodelled steering and tire dynamics",
    "CMA-ES tunes 4 Q/R weights per speed; gains still come from the DARE",
  ], { x: 8.45, y: 3.1, w: 4.25, h: 2.1, fontSize: 14 });

  const speeds = ["1.5", "2.5", "3.5", "4.5", "5.5", "6.5", "7.5", "8.5", "9.5", "10.5", "11.5", "12.5"];
  s.addChart(pres.charts.LINE, [
    { name: "Untuned", labels: speeds, values: [211.4, 119.4, 87.1, 72.1, 63.7, 58.2, 54.2, 51.1, 48.4, 46.1, 44.0, 42.2] },
    { name: "Tuned", labels: speeds, values: [40.2, 27.9, 18.3, 15.8, 14.8, 14.2, 13.3, 12.4, 11.8, 12.1, 11.3, 13.5] },
  ], { x: 8.45, y: 4.75, w: 4.25, h: 2.4, chartColors: [THEME.colors.accent2, THEME.colors.accent1],
    lineSize: 2, lineDataSymbol: "circle", lineDataSymbolSize: 5, showLegend: true, legendPos: "t",
    showTitle: true, title: "Roll-angle gain vs speed", ...CHART_TEXT, catAxisLabelRotate: 0,
    catAxisLabelFontSize: 9, showCatAxisTitle: false, valGridLine: { color: GRID, size: 0.75 } });

  s.addNotes("Gains designed directly on the paper model work above about 8 m/s, but at low speed the servo "
    + "saturates and the loop limit-cycles. Raising the servo limit to 30 Nm does not remove it; lowering the "
    + "bandwidth does. So for each of the 12 speed breakpoints CMA-ES tunes the LQR weights in closed loop on the "
    + "nonlinear model, while the gains themselves are still solved from the paper model; the tuned roll gain is "
    + "about one fifth of the design value. On 78 held-out cases (in-between speeds, mirrored and larger "
    + "disturbances) the tuned table recovers 76; the two failures are holding a 3 degree lean at 1.5 m/s.");
}

// ---------- Slide 3: straight-line results ----------
{
  const s = pres.addSlide({ masterName: "LQI_CONTENT" });
  s.addText("Upright and back on the line at every tested speed", { placeholder: "title" });
  const vw = 6.75, vh = vw * 540 / 1360;
  [["4", 1.45], ["8", 1.45 + vh + 0.15]].forEach(([speed, y]) => {
    s.addMedia({ type: "video", path: path.join(DOCS, `lqi_videos/straight_v${speed}.mp4`), x: 0.6, y, w: vw, h: vh,
      cover: dataUri(path.join(DOCS, `lqi_videos/straight_v${speed}.png`)) });
  });

  stat(s, 7.75, 1.45, 4.95, "66 / 66", "cases upright and back on the line (11 speeds × 6 disturbances)", C.accent1, "stat path");
  caption(s, "Videos: 4 m/s (top) and 8 m/s (bottom), 40 Nm roll pulse + 200 N side push for 0.2 s at t = 2 s. "
    + "Green: target line, orange: path driven; right: live signals.", { x: 7.75, y: 3.05, w: 4.95, h: 0.62, fontSize: 12 });
  // Log scale with value labels: the line-hold offsets are millimetres next to metres.
  text(s, "Final lateral offset (log scale)", { x: 7.75, y: 3.78, w: 4.95, h: 0.3, fontSize: 12, bold: true,
    color: C.text2, margin: 0 });
  s.addImage({ path: path.join(HERE, "chart_offset_log.png"), x: 7.75, y: 4.1, w: 4.95, h: 4.95 * 748 / 1425,
    altText: "Final lateral offset by speed on a log scale: balance only ends 1.5 to 8.5 m off the line; with line hold 18 cm at 1.5 m/s, about 3 cm at 2 to 2.5 m/s, 6 mm at 3 m/s and 0.4 to 1.5 mm from 4 m/s up" });
  caption(s, "Final offset at 30 s (≤ 2 m/s), 20 s (≤ 3 m/s), 15 s otherwise", { x: 7.75, y: 6.8, w: 4.95, h: 0.35 });

  s.addNotes("The two videos show 4 and 8 m/s with the same disturbance at t = 2 s: the bike is pushed about 0.1 m "
    + "off the line and steers back. Across 11 speeds and 6 disturbances (initial roll, plus or minus 40 Nm roll "
    + "pulse, plus or minus 200 N side push, combined) all 66 cases stay upright and return to the line. From 3 m/s "
    + "the final offset is at most about 1 cm; at 1.5 m/s it is 0.03 to 0.3 m after 30 s and still shrinking. "
    + "Without the outer loop the bike stays upright but leaves on a new heading, 1.5 to 8.5 m off the line.");
}

// ---------- Slide 4: limitations and next steps ----------
{
  const s = pres.addSlide({ masterName: "LQI_CONTENT" });
  s.addText("Open issues: low speed, servo torque, sensor delay", { placeholder: "title" });
  s.addMedia({ type: "video", path: path.join(DOCS, "lqi_videos/straight_v1.5.mp4"), x: 0.6, y: 1.45, w: 6.55, h: 6.55 * 540 / 1360,
    cover: dataUri(path.join(DOCS, "lqi_videos/straight_v1.5.png")) });
  caption(s, "1.5 m/s: upright, but back on the line only after about 30 s", { x: 0.6, y: 4.13, w: 6.55, h: 0.35 });

  const speeds = ["1.5", "2", "3", "4", "6", "8", "10", "12.5"];
  s.addChart(pres.charts.LINE, [
    { name: "Tuned LQI (position servo)", labels: speeds, values: [31, 106, 112, 119, 112, 125, 144, 400] },
    { name: "Existing LQR (torque)", labels: speeds, values: [0, 125, 144, 162, 269, 400, 400, 400] },
  ], { x: 0.6, y: 4.55, w: 6.55, h: 2.45, chartColors: [THEME.colors.accent1, THEME.colors.accent3],
    lineSize: 2, lineDataSymbol: "circle", lineDataSymbolSize: 7, showLegend: true, legendPos: "r",
    showTitle: true, title: "Largest recovered roll pulse (Nm) · 400 = ceiling, 0 = none", ...CHART_TEXT,
    valAxisMaxVal: 400, valGridLine: { color: GRID, size: 0.75 } });

  card(s, 7.6, 1.45, 5.1, 2.5, "risks card");
  text(s, "Found in simulation", { x: 7.85, y: 1.62, w: 4.6, h: 0.4, fontSize: 17, bold: true, color: C.accent2, margin: 0 });
  bullets(s, [
    "5 Nm servo: falls at 2, 4 and 8 m/s",
    "20 ms sensing delay: oscillation at 12 m/s",
    "1.5 m/s: slow return; a held 3° lean falls",
    "Torque LQR keeps more margin at 6–10 m/s",
  ], { x: 7.85, y: 2.1, w: 4.65, h: 1.75 });

  card(s, 7.6, 4.15, 5.1, 2.85, "next steps card");
  text(s, "Next steps", { x: 7.85, y: 4.32, w: 4.6, h: 0.4, fontSize: 17, bold: true, color: C.accent1, margin: 0 });
  bullets(s, [
    "Measure the model parameters on the vehicle and redesign the gain table",
    "Confirm servo torque and bandwidth; retune with delay, noise and servo limits in the loop",
    "Hardware-in-the-loop via the ROS 2 bridge, then track tests",
  ], { x: 7.85, y: 4.8, w: 4.65, h: 2.1 });

  s.addNotes("At 1.5 m/s the roll loop itself takes about 5 to 6 s to settle, so the outer loop has to be very slow "
    + "and the bike needs about 30 s to get back to the line. The robustness checks point at two hardware questions: "
    + "with only 5 Nm of servo torque the bike falls at 2, 4 and 8 m/s, and 20 ms of sensing delay makes 12 m/s "
    + "oscillate. The existing torque-commanded LQR tolerates larger roll pulses at 6 to 10 m/s, mainly because the "
    + "LQI acts through the rate-limited position servo. Next: measure the real parameters, confirm the servo spec "
    + "and retune with delay and noise in the loop before hardware tests.");
}

pres.writeFile({ fileName: OUT }).then(async (file) => {
  if (APPLY_THEME) {
    const { applyTheme } = require(APPLY_THEME);
    await applyTheme(file, THEME);
  }
  console.log("wrote", file);
});
